#include "io/gimbal_v3_lite_link.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <numbers>
#include <poll.h>
#include <stdexcept>
#include <termios.h>
#include <unistd.h>

namespace sf2::io
{
namespace
{
constexpr auto kCommandInterval = std::chrono::milliseconds(10);
constexpr auto kSyncInterval = std::chrono::milliseconds(100);
constexpr auto kStateFreshness = std::chrono::milliseconds(50);
constexpr auto kWriteTimeout = std::chrono::milliseconds(4);
constexpr std::size_t kHistoryCapacity = 256;

bool timestamp_is_newer(const std::uint32_t candidate, const std::uint32_t previous)
{
  return static_cast<std::int32_t>(candidate - previous) > 0;
}

speed_t baud_constant(const int baud)
{
  if (baud == 115200) return B115200;
  if (baud == 230400) return B230400;
  throw std::invalid_argument("unsupported V3-lite baud: " + std::to_string(baud));
}
}

std::uint32_t GimbalV3LiteLink::vision_now_us()
{
  return static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}

GimbalV3LiteLink::GimbalV3LiteLink(const std::string & device, const int baud)
: baud_(baud)
{
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) throw std::runtime_error("failed to open V3-lite serial: " + std::string(std::strerror(errno)));
  termios options{};
  if (::tcgetattr(fd_, &options) != 0) {
    ::close(fd_); fd_ = -1;
    throw std::runtime_error("failed to read V3-lite serial settings");
  }
  ::cfmakeraw(&options);
  const auto speed = baud_constant(baud);
  ::cfsetispeed(&options, speed);
  ::cfsetospeed(&options, speed);
  if (::tcsetattr(fd_, TCSANOW, &options) != 0) {
    ::close(fd_); fd_ = -1;
    throw std::runtime_error("failed to configure V3-lite serial");
  }
  gimbal_v3_lite_parser_init(&parser_);
  next_sync_ = std::chrono::steady_clock::now();
  reader_ = std::thread(&GimbalV3LiteLink::read_loop, this);
}

GimbalV3LiteLink::~GimbalV3LiteLink()
{
  stop_reader();
  if (fd_ >= 0) ::close(fd_);
}

void GimbalV3LiteLink::stop_reader()
{
  stop_.store(true);
  if (reader_.joinable()) reader_.join();
}

void GimbalV3LiteLink::record_error(const std::string & error, const bool write)
{
  std::lock_guard<std::mutex> lock(counters_mutex_);
  counters_.last_error = error;
  write ? ++counters_.write_errors : ++counters_.read_errors;
}

GimbalV3LiteLink::WriteResult GimbalV3LiteLink::write_full_locked(
  const std::vector<std::uint8_t> & bytes, const char * purpose,
  const std::chrono::milliseconds timeout,
  const std::function<bool()> & still_valid)
{
  std::size_t offset = 0;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (offset < bytes.size()) {
    if (still_valid && !still_valid()) return WriteResult::canceled;
    const auto count = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
    if (count > 0) {offset += static_cast<std::size_t>(count); continue;}
    if (count < 0 && errno == EINTR) continue;
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) break;
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    pollfd descriptor{fd_, POLLOUT, 0};
    if (::poll(&descriptor, 1, static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count())) < 0 &&
        errno == EINTR) continue;
  }
  if (offset != bytes.size()) {
    record_error(std::string(purpose) + " write failed", true);
    return WriteResult::failed;
  }
  std::lock_guard<std::mutex> lock(counters_mutex_);
  counters_.tx_bytes += bytes.size();
  return WriteResult::success;
}

GimbalV3LiteSendResult GimbalV3LiteLink::send_checked(
  protocol::AbsoluteAimCommand command, const std::uint32_t reference_vision_time_us,
  const std::function<bool()> & still_valid, const bool enforce_rate_limit)
{
  std::lock_guard<std::mutex> tx_lock(tx_mutex_);
  const auto now = std::chrono::steady_clock::now();
  if (enforce_rate_limit && last_command_tx_.time_since_epoch().count() != 0 &&
      now - last_command_tx_ < kCommandInterval) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.rate_limited_commands;
    return {GimbalV3LiteSendStatus::rate_limited, command};
  }
  const auto state = latest_state_sample();
  if (!state || now < state->received_at ||
      now - state->received_at > kStateFreshness ||
      !state->state.attitude_valid) {
    return {GimbalV3LiteSendStatus::unavailable, command};
  }
  const auto state_deadline = state->received_at + kStateFreshness;
  if (!command_sequence_epoch_ ||
      *command_sequence_epoch_ != state->state.pose_epoch) {
    command_sequence_ = static_cast<std::uint16_t>(state->state.ack_command_sequence + 1u);
    command_sequence_epoch_ = state->state.pose_epoch;
  }
  command.sequence = command_sequence_;
  command.pose_epoch = state->state.pose_epoch;
  std::uint64_t mapping_generation = 0;
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    if (!clock_sync_.valid(vision_now_us()) ||
        clock_sync_.generation() != state->clock_generation) {
      return {GimbalV3LiteSendStatus::unavailable, command};
    }
    const auto mapped = clock_sync_.vision_to_ec(reference_vision_time_us);
    if (!mapped) return {GimbalV3LiteSendStatus::unavailable, command};
    command.reference_time_ec_us = *mapped;
    command.reference_time_valid = true;
    mapping_generation = clock_sync_.generation();
  }
  const auto transaction_available = [&]() {
    if (std::chrono::steady_clock::now() > state_deadline) return false;
    const auto current_state = latest_state_sample();
    if (!current_state ||
        current_state->state.pose_epoch != command.pose_epoch ||
        current_state->clock_generation != mapping_generation) {
      return false;
    }
    std::lock_guard<std::mutex> lock(sync_mutex_);
    return clock_sync_.valid(vision_now_us()) &&
           clock_sync_.generation() == mapping_generation;
  };
  if (!transaction_available()) {
    command_sequence_epoch_.reset();
    return {GimbalV3LiteSendStatus::unavailable, command};
  }
  const auto bytes = protocol::encode_command(command);
  if (bytes.empty()) return {GimbalV3LiteSendStatus::failed, command};
  const auto transaction_still_valid = [&]() {
    return (!still_valid || still_valid()) && transaction_available();
  };
  const auto result = write_full_locked(
    bytes, "command", kWriteTimeout, transaction_still_valid);
  if (result == WriteResult::canceled) return {GimbalV3LiteSendStatus::canceled, command};
  if (result == WriteResult::failed) return {GimbalV3LiteSendStatus::failed, command};
  ++command_sequence_;
  last_command_tx_ = now;
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.command_frames;
  return {GimbalV3LiteSendStatus::sent, command};
}

void GimbalV3LiteLink::maybe_send_sync()
{
  const auto now = std::chrono::steady_clock::now();
  if (now < next_sync_) return;
  const auto t1 = vision_now_us();
  const auto id = sync_id_++;
  const auto bytes = protocol::encode_lite_sync_request({id, t1});
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (write_full_locked(bytes, "sync", kWriteTimeout) != WriteResult::success) {
      next_sync_ = now + kSyncInterval;
      return;
    }
  }
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    pending_syncs_.emplace_back(id, t1);
    if (pending_syncs_.size() > 32u) pending_syncs_.pop_front();
  }
  next_sync_ = now + kSyncInterval;
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.sync_requests;
}

void GimbalV3LiteLink::read_loop()
{
  while (!stop_.load()) {
    maybe_send_sync();
    pollfd descriptor{fd_, POLLIN, 0};
    const auto ready = ::poll(&descriptor, 1, 10);
    if (ready < 0) {
      if (errno != EINTR) record_error("V3-lite serial poll failed", false);
      continue;
    }
    if (ready == 0) continue;
    std::array<std::uint8_t, 256> bytes{};
    const auto count = ::read(fd_, bytes.data(), bytes.size());
    if (count < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        record_error("V3-lite serial read failed", false);
      }
      continue;
    }
    if (count == 0) continue;
    {
      std::lock_guard<std::mutex> lock(counters_mutex_);
      counters_.rx_bytes += static_cast<std::size_t>(count);
    }
    for (ssize_t index = 0; index < count; ++index) {
      gimbal_v3_lite_frame_t frame{};
      if (gimbal_v3_lite_parser_feed_byte(&parser_, bytes[index], &frame)) process_frame(frame);
    }
    std::lock_guard<std::mutex> lock(counters_mutex_);
    counters_.crc_errors = parser_.crc_errors;
    counters_.type_errors = parser_.type_errors;
  }
}

void GimbalV3LiteLink::process_frame(const gimbal_v3_lite_frame_t & frame)
{
  if (frame.message_type == GIMBAL_V3_LITE_MSG_POSE) {
    process_pose(frame, std::chrono::steady_clock::now());
  } else if (frame.message_type == GIMBAL_V3_LITE_MSG_SYNC_RESPONSE) {
    process_sync_response(frame);
  }
}

void GimbalV3LiteLink::process_pose(
  const gimbal_v3_lite_frame_t & frame,
  const std::chrono::steady_clock::time_point received_at)
{
  auto state = protocol::decode_pose(
    std::span<const std::uint8_t>(frame.bytes, frame.size));
  if (!state || !state->attitude_valid) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_pose_frames;
    return;
  }
  std::optional<std::uint32_t> mapped;
  std::uint64_t mapping_generation = 0;
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    if (clock_sync_.valid(vision_now_us())) {
      mapped = static_cast<std::uint32_t>(
        static_cast<std::int64_t>(state->sample_time_ec_us) -
        static_cast<std::int64_t>(std::llround(clock_sync_.offset_us())));
      mapping_generation = clock_sync_.generation();
    }
  }
  if (!mapped) return;
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (clock_sync_generation() != mapping_generation) return;
  const auto & q = state->attitude;
  state->yaw_rad = std::atan2(
    2.0 * (q.w() * q.z() + q.x() * q.y()),
    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
  state->pitch_down_rad = -std::asin(std::clamp(
    2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0));
  if (latest_state_ && latest_state_->state.pose_epoch == state->pose_epoch &&
      state->sample_time_ec_us == latest_state_->state.sample_time_ec_us) {
    std::lock_guard<std::mutex> count_lock(counters_mutex_);
    ++counters_.duplicate_pose_frames;
    return;
  }
  if (latest_state_ && latest_state_->state.pose_epoch == state->pose_epoch &&
      !timestamp_is_newer(
        state->sample_time_ec_us, latest_state_->state.sample_time_ec_us)) {
    std::lock_guard<std::mutex> count_lock(counters_mutex_);
    ++counters_.reordered_pose_frames;
    return;
  }
  if (latest_state_ && latest_state_->state.pose_epoch == state->pose_epoch) {
    const auto delta_us =
      state->sample_time_ec_us - latest_state_->state.sample_time_ec_us;
    if (delta_us >= 500u &&
        delta_us < static_cast<std::uint32_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(
            kStateFreshness).count())) {
      const auto delta_s = static_cast<double>(delta_us) * 1e-6;
      state->yaw_rate_rad_s = std::remainder(
        state->yaw_rad - latest_state_->state.yaw_rad,
        2.0 * std::numbers::pi) / delta_s;
      state->pitch_down_rate_rad_s =
        (state->pitch_down_rad - latest_state_->state.pitch_down_rad) / delta_s;
    }
  }
  if (latest_state_ && latest_state_->state.pose_epoch != state->pose_epoch) {
    states_.clear();
  }
  latest_state_ = GimbalV3LiteStateSample{
    *state, *mapped, received_at, mapping_generation};
  states_.push_back(*latest_state_);
  if (states_.size() > kHistoryCapacity) states_.pop_front();
  std::lock_guard<std::mutex> count_lock(counters_mutex_);
  ++counters_.pose_frames;
}

void GimbalV3LiteLink::process_sync_response(const gimbal_v3_lite_frame_t & frame)
{
  const auto response = protocol::decode_lite_sync_response(
    std::span<const std::uint8_t>(frame.bytes, frame.size));
  if (!response) return;
  const auto t4 = vision_now_us();
  bool generation_changed = false;
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    const auto match = std::find_if(
      pending_syncs_.begin(), pending_syncs_.end(),
      [&](const auto & item) {
        return item.first == response->sync_id &&
               item.second == response->t1_vision_us;
      });
    if (match == pending_syncs_.end()) return;
    const auto generation_before = clock_sync_.generation();
    clock_sync_.add_exchange(
      response->t1_vision_us, response->t2_ec_receive_us,
      response->t3_ec_send_us, t4);
    generation_changed = clock_sync_.generation() != generation_before;
    pending_syncs_.erase(pending_syncs_.begin(), std::next(match));
  }
  if (generation_changed) {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    states_.clear();
    latest_state_.reset();
  }
  std::lock_guard<std::mutex> count_lock(counters_mutex_);
  ++counters_.sync_responses;
}

std::optional<GimbalV3LitePose> GimbalV3LiteLink::pose_at(
  const std::uint32_t vision_time_us) const
{
  const auto generation = clock_sync_generation();
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (states_.size() < 2u) return std::nullopt;
  for (std::size_t index = 1u; index < states_.size(); ++index) {
    const auto & before = states_[index - 1u];
    const auto & after = states_[index];
    const auto from_before =
      static_cast<std::int32_t>(vision_time_us - before.vision_time_us);
    const auto until_after =
      static_cast<std::int32_t>(after.vision_time_us - vision_time_us);
    if (before.clock_generation != generation ||
        after.clock_generation != generation ||
        before.state.pose_epoch != after.state.pose_epoch ||
        from_before < 0 || until_after < 0) continue;
    const auto span_us = after.vision_time_us - before.vision_time_us;
    if (span_us == 0u) return std::nullopt;
    const auto alpha =
      static_cast<double>(static_cast<std::uint32_t>(from_before)) /
      static_cast<double>(span_us);
    return GimbalV3LitePose{
      after.state.pose_epoch, vision_time_us,
      before.state.attitude.slerp(alpha, after.state.attitude),
      after.received_at, generation, true,
      after.state.yaw_rate_rad_s, after.state.pitch_down_rate_rad_s};
  }
  return std::nullopt;
}

std::optional<GimbalV3LiteStateSample>
GimbalV3LiteLink::latest_state_sample() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return latest_state_;
}

bool GimbalV3LiteLink::state_fresh() const
{
  const auto state = latest_state_sample();
  return state && std::chrono::steady_clock::now() >= state->received_at &&
    std::chrono::steady_clock::now() - state->received_at <= kStateFreshness;
}

bool GimbalV3LiteLink::clock_sync_valid() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.valid(vision_now_us());
}

std::uint64_t GimbalV3LiteLink::clock_sync_generation() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.generation();
}

std::int64_t GimbalV3LiteLink::clock_sync_remaining_us() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.remaining_validity_us(vision_now_us());
}

std::optional<std::uint32_t> GimbalV3LiteLink::ec_time_for(
  const std::uint32_t vision_time_us) const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  if (!clock_sync_.valid(vision_now_us())) return std::nullopt;
  return clock_sync_.vision_to_ec(vision_time_us);
}

double GimbalV3LiteLink::clock_offset_us() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.offset_us();
}

double GimbalV3LiteLink::clock_rtt_us() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.round_trip_us();
}

GimbalV3LiteCounters GimbalV3LiteLink::counters() const
{
  std::lock_guard<std::mutex> lock(counters_mutex_);
  return counters_;
}

}  // namespace sf2::io

