#include "io/gimbal_v3_link.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <poll.h>
#include <span>
#include <stdexcept>
#include <termios.h>
#include <unistd.h>

#include "gimbal_v3_wire.h"

namespace sf2
{
namespace io
{
namespace
{

constexpr auto kReferenceInterval = std::chrono::milliseconds(10);
constexpr auto kWriteTimeout = std::chrono::milliseconds(4);
constexpr auto kSyncSafetyReserve = std::chrono::milliseconds(10);
constexpr auto kInitialSyncInterval = std::chrono::milliseconds(100);
constexpr auto kSteadySyncInterval = std::chrono::seconds(1);
constexpr auto kStateFreshness = std::chrono::milliseconds(100);
constexpr std::size_t kPendingSyncCapacity = 32;
constexpr std::size_t kStateHistoryCapacity = 256;
constexpr double kShadowQuaternionNormTolerance = 0.001;
constexpr std::uint16_t kUnsafeStateStatusMask = (1u << 7) | (1u << 8);

class ScopedFd
{
public:
  explicit ScopedFd(int fd) : fd_(fd) {}

  ~ScopedFd()
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  ScopedFd(const ScopedFd &) = delete;
  ScopedFd & operator=(const ScopedFd &) = delete;

  void release() { fd_ = -1; }

private:
  int fd_;
};

speed_t baud_constant(int baud)
{
  switch (baud) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    default:
      throw std::invalid_argument("unsupported V3 serial baud: " + std::to_string(baud));
  }
}

}  // namespace

std::uint32_t GimbalV3Link::vision_now_us()
{
  return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count());
}

std::int64_t GimbalV3Link::modular_delta(std::uint32_t later, std::uint32_t earlier)
{
  const auto raw = later - earlier;
  if (raw <= static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())) {
    return static_cast<std::int64_t>(raw);
  }
  return static_cast<std::int64_t>(raw) - (INT64_C(1) << 32);
}

GimbalV3Link::GimbalV3Link(const std::string & device, int baud)
{
  baud_ = baud;
  const auto speed = baud_constant(baud);
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    throw std::runtime_error(
      "failed to open V3 serial device " + device + ": " + std::strerror(errno));
  }
  ScopedFd construction_fd(fd_);

  termios options{};
  if (::tcgetattr(fd_, &options) != 0) {
    const auto error = std::string(std::strerror(errno));
    throw std::runtime_error("failed to read V3 serial settings: " + error);
  }
  ::cfmakeraw(&options);
  ::cfsetispeed(&options, speed);
  ::cfsetospeed(&options, speed);
  if (::tcsetattr(fd_, TCSANOW, &options) != 0) {
    const auto error = std::string(std::strerror(errno));
    throw std::runtime_error("failed to configure V3 serial device: " + error);
  }

  gimbal_v3_parser_init(&parser_);
  next_sync_ = std::chrono::steady_clock::now() + kInitialSyncInterval;
  reader_ = std::thread(&GimbalV3Link::read_loop, this);
  construction_fd.release();
}

GimbalV3Link::~GimbalV3Link()
{
  stop_reader();
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

void GimbalV3Link::stop_reader()
{
  stop_.store(true);
  if (reader_.joinable()) {
    reader_.join();
  }
}

GimbalV3Link::WriteResult GimbalV3Link::write_full_locked(
  const std::vector<std::uint8_t> & bytes, const char * purpose,
  const std::chrono::milliseconds timeout,
  const std::function<bool()> & still_valid)
{
  std::size_t offset = 0;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  const auto fail = [&](int error) {
    record_error(
      std::string("V3 ") + purpose + " write failed: " + std::strerror(error), true);
    return WriteResult::failed;
  };
  while (offset < bytes.size()) {
    if (still_valid && !still_valid()) {
      return WriteResult::canceled;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      return fail(ETIMEDOUT);
    }
    const auto written = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
    if (written > 0) {
      offset += static_cast<std::size_t>(written);
      continue;
    }
    if (written < 0 && errno == EINTR) {
      continue;
    }
    if (written == 0) {
      return fail(EIO);
    }
    if (errno != EAGAIN && errno != EWOULDBLOCK) {
      return fail(errno);
    }

    while (true) {
      if (still_valid && !still_valid()) {
        return WriteResult::canceled;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return fail(ETIMEDOUT);
      }
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - now).count();
      pollfd descriptor{fd_, POLLOUT, 0};
      const auto polled = ::poll(&descriptor, 1, static_cast<int>(remaining));
      if (polled > 0) {
        if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
          return fail(EIO);
        }
        if ((descriptor.revents & POLLOUT) != 0) {
          break;
        }
        continue;
      }
      if (polled == 0) {
        if (still_valid && !still_valid()) {
          return WriteResult::canceled;
        }
        return fail(ETIMEDOUT);
      }
      if (errno != EINTR) {
        return fail(errno);
      }
    }
  }

  std::lock_guard<std::mutex> lock(counters_mutex_);
  counters_.tx_bytes += bytes.size();
  return WriteResult::success;
}

bool GimbalV3Link::send(
  protocol::GimbalReference reference, std::uint32_t vision_time_us)
{
  return send_checked(reference, vision_time_us).sent();
}

GimbalV3SendResult GimbalV3Link::send_checked(
  protocol::GimbalReference reference, const std::uint32_t vision_time_us,
  const std::function<bool()> & still_valid, const bool enforce_rate_limit)
{
  std::lock_guard<std::mutex> tx_lock(tx_mutex_);
  const auto now = std::chrono::steady_clock::now();
  if (still_valid && !still_valid()) {
    return {GimbalV3SendStatus::canceled, reference, reference_sequence_};
  }
  if (enforce_rate_limit &&
      last_reference_tx_ != std::chrono::steady_clock::time_point::min() &&
      now - last_reference_tx_ < kReferenceInterval)
  {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.rate_limited_references;
    return {GimbalV3SendStatus::rate_limited, reference, reference_sequence_};
  }

  double clock_offset_us = 0.0;
  double clock_rtt_us = 0.0;
  const auto wire_time_us =
    (static_cast<std::int64_t>(GIMBAL_V3_REFERENCE_FRAME_SIZE) * 10 * 1000000 +
    baud_ - 1) / baud_;
  const auto sync_margin_us =
    std::chrono::duration_cast<std::chrono::microseconds>(
      kWriteTimeout + kSyncSafetyReserve).count() + wire_time_us;
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    reference.time_sync_valid =
      clock_sync_.valid_for(vision_now_us(), sync_margin_us);
    reference.reference_time_ec_us = clock_sync_.vision_to_ec(vision_time_us).value_or(0u);
    if (reference.time_sync_valid) {
      clock_offset_us = clock_sync_.offset_us();
      clock_rtt_us = clock_sync_.round_trip_us();
    }
    if (!reference.time_sync_valid) {
      reference.fire_request = false;
      reference.velocity_valid = false;
      reference.acceleration_valid = false;
      reference.yaw_rate_rad_s = 0.0;
      reference.pitch_down_rate_rad_s = 0.0;
      reference.yaw_acceleration_rad_s2 = 0.0;
      reference.pitch_down_acceleration_rad_s2 = 0.0;
    }
  }
  const auto bytes = protocol::encode_reference(reference, reference_sequence_, vision_now_us());
  if (bytes.empty()) {
    record_error("V3 reference encoding rejected values", true);
    return {GimbalV3SendStatus::failed, reference, reference_sequence_};
  }
  const auto write_result =
    write_full_locked(bytes, "reference", kWriteTimeout, still_valid);
  if (write_result == WriteResult::canceled) {
    return {GimbalV3SendStatus::canceled, reference, reference_sequence_};
  }
  if (write_result != WriteResult::success) {
    return {GimbalV3SendStatus::failed, reference, reference_sequence_};
  }

  const auto sent_sequence = reference_sequence_++;
  last_reference_tx_ = now;
  const auto wire_reference = protocol::decode_reference(
    std::span<const std::uint8_t>(bytes.data(), bytes.size())).value_or(reference);
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.reference_frames;
  counters_.last_reference_sequence = sent_sequence;
  counters_.last_reference_bytes = bytes;
  return {
    GimbalV3SendStatus::sent, wire_reference, sent_sequence, clock_offset_us, clock_rtt_us};
}

void GimbalV3Link::maybe_send_sync()
{
  const auto now = std::chrono::steady_clock::now();
  if (now < next_sync_) {
    return;
  }

  const auto t1 = vision_now_us();
  std::uint16_t id;
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    id = sync_id_++;
  }
  const auto bytes = protocol::encode_sync_request({id, t1}, sync_sequence_++, t1);
  WriteResult write_result;
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    write_result = write_full_locked(bytes, "sync request", kWriteTimeout);
  }
  if (write_result != WriteResult::success) {
    next_sync_ = now + kInitialSyncInterval;
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    pending_syncs_.emplace_back(id, t1);
    if (pending_syncs_.size() > kPendingSyncCapacity) {
      pending_syncs_.pop_front();
    }
  }
  const auto request_count = counters().sync_requests;
  next_sync_ = now + (request_count < 9 ? kInitialSyncInterval : kSteadySyncInterval);
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.sync_requests;
}

void GimbalV3Link::read_loop()
{
  while (!stop_.load()) {
    maybe_send_sync();
    pollfd descriptor{fd_, POLLIN, 0};
    const auto polled = ::poll(&descriptor, 1, 10);
    if (polled < 0) {
      if (errno != EINTR) {
        record_error(std::string("V3 serial poll failed: ") + std::strerror(errno), false);
      }
      continue;
    }
    if (polled > 0 && (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      record_error("V3 serial device disconnected", false);
      return;
    }
    if (polled == 0 || (descriptor.revents & POLLIN) == 0) {
      continue;
    }

    std::array<std::uint8_t, 256> bytes{};
    const auto count = ::read(fd_, bytes.data(), bytes.size());
    if (count <= 0) {
      if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        record_error(std::string("V3 serial read failed: ") + std::strerror(errno), false);
      }
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(counters_mutex_);
      counters_.rx_bytes += static_cast<std::size_t>(count);
    }
    for (ssize_t index = 0; index < count; ++index) {
      gimbal_v3_frame_t frame{};
      if (gimbal_v3_parser_feed_byte(
          &parser_, bytes[static_cast<std::size_t>(index)], &frame))
      {
        process_frame(frame);
      }
    }
    refresh_parser_counters();
  }
}

void GimbalV3Link::process_frame(const gimbal_v3_frame_t & frame)
{
  const auto received_at = std::chrono::steady_clock::now();
  if (frame.message_type == GIMBAL_V3_MSG_STATE) {
    process_state(frame, received_at);
  } else if (frame.message_type == GIMBAL_V3_MSG_TELEMETRY) {
    process_telemetry(frame, received_at);
  } else if (frame.message_type == GIMBAL_V3_MSG_SYNC_RESPONSE) {
    process_sync_response(frame);
  }
}

void GimbalV3Link::process_state(
  const gimbal_v3_frame_t & frame, std::chrono::steady_clock::time_point received_at)
{
  const auto state = protocol::decode_state(
    std::span<const std::uint8_t>(frame.bytes, frame.size));
  if (!state) {
    gimbal_v3_state_t wire{};
    bool invalid_quaternion = false;
    bool unsafe_status = false;
    if (gimbal_v3_decode_state(frame.bytes, frame.size, &wire)) {
      unsafe_status = (wire.status_flags & kUnsafeStateStatusMask) != 0;
      const double squared_norm =
        static_cast<double>(wire.qw_q14) * wire.qw_q14 +
        static_cast<double>(wire.qx_q14) * wire.qx_q14 +
        static_cast<double>(wire.qy_q14) * wire.qy_q14 +
        static_cast<double>(wire.qz_q14) * wire.qz_q14;
      const double norm = std::sqrt(squared_norm) / 16384.0;
      invalid_quaternion = std::abs(norm - 1.0) > kShadowQuaternionNormTolerance;
    }
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_state_frames;
    ++counters_.decode_invalid_state_frames;
    if (unsafe_status) {
      ++counters_.unsafe_rejected_state_frames;
    }
    if (invalid_quaternion) {
      ++counters_.invalid_quaternion_frames;
    }
    return;
  }

  if (std::abs(state->raw_attitude_norm - 1.0) > kShadowQuaternionNormTolerance) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_quaternion_frames;
  }

  std::lock_guard<std::mutex> state_lock(state_mutex_);
  if (last_state_sequence_) {
    if (frame.sequence == *last_state_sequence_) {
      std::lock_guard<std::mutex> lock(counters_mutex_);
      ++counters_.duplicate_state_frames;
      if ((state->status_flags & kUnsafeStateStatusMask) != 0) {
        ++counters_.unsafe_rejected_state_frames;
      }
      return;
    }
    if (!gimbal_v3_sequence_is_newer(frame.sequence, *last_state_sequence_)) {
      std::lock_guard<std::mutex> lock(counters_mutex_);
      ++counters_.reordered_state_frames;
      if ((state->status_flags & kUnsafeStateStatusMask) != 0) {
        ++counters_.unsafe_rejected_state_frames;
      }
      return;
    }
  }

  std::optional<std::uint32_t> mapped;
  {
    std::lock_guard<std::mutex> sync_lock(sync_mutex_);
    if (clock_sync_.valid(vision_now_us())) {
      mapped = static_cast<std::uint32_t>(
        static_cast<std::int64_t>(frame.sender_time_us) -
        static_cast<std::int64_t>(std::llround(clock_sync_.offset_us())));
    }
  }
  if (!mapped) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_state_frames;
    if (last_state_sequence_) {
      ++counters_.post_lock_unsynced_state_frames;
    }
    if ((state->status_flags & kUnsafeStateStatusMask) != 0) {
      ++counters_.unsafe_rejected_state_frames;
    }
    return;
  }

  last_state_sequence_ = frame.sequence;
  latest_state_ = *state;
  latest_state_received_ = received_at;
  latest_state_sample_ = GimbalV3StateSample{*state, frame.sequence, *mapped, received_at};
  states_.push_back(*latest_state_sample_);
  if (states_.size() > kStateHistoryCapacity) {
    states_.pop_front();
  }
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.state_frames;
}

void GimbalV3Link::process_telemetry(
  const gimbal_v3_frame_t & frame, std::chrono::steady_clock::time_point received_at)
{
  const auto value = protocol::decode_control_telemetry(
    std::span<const std::uint8_t>(frame.bytes, frame.size));
  if (!value) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_telemetry_frames;
    return;
  }
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    latest_telemetry_ = *value;
    latest_telemetry_sample_ = GimbalV3TelemetrySample{*value, frame.sequence, received_at};
  }
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.telemetry_frames;
}

void GimbalV3Link::process_sync_response(const gimbal_v3_frame_t & frame)
{
  const auto response = protocol::decode_sync_response(
    std::span<const std::uint8_t>(frame.bytes, frame.size));
  if (!response) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_sync_responses;
    return;
  }

  const auto t4 = vision_now_us();
  // Match process_state/pose_at lock order. No pose from an incompatible clock
  // mapping survives an anomaly or a post-expiry reacquisition.
  std::lock_guard<std::mutex> state_lock(state_mutex_);
  std::lock_guard<std::mutex> sync_lock(sync_mutex_);
  const auto pending = std::find_if(
    pending_syncs_.begin(), pending_syncs_.end(), [&](const auto & item) {
      return item.first == response->sync_id && item.second == response->t1_vision_us;
    });
  if (pending == pending_syncs_.end()) {
    std::lock_guard<std::mutex> lock(counters_mutex_);
    ++counters_.invalid_sync_responses;
    return;
  }
  pending_syncs_.erase(pending);
  const auto generation = clock_sync_.generation();
  clock_sync_.add_exchange(
    response->t1_vision_us, response->t2_ec_receive_us, response->t3_ec_send_us, t4);
  if (generation != clock_sync_.generation()) {
    states_.clear();
    latest_state_.reset();
    latest_state_sample_.reset();
  }
  std::lock_guard<std::mutex> lock(counters_mutex_);
  ++counters_.sync_responses;
}

std::optional<GimbalV3Pose> GimbalV3Link::pose_at(std::uint32_t query) const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!clock_sync_valid()) return std::nullopt;
  if (!latest_state_ ||
      std::chrono::steady_clock::now() - latest_state_received_ >= kStateFreshness)
  {
    return std::nullopt;
  }

  for (std::size_t index = 1; index < states_.size(); ++index) {
    const auto & before = states_[index - 1];
    const auto & after = states_[index];
    if (before.state.pose_epoch != after.state.pose_epoch) {
      continue;
    }
    const auto total = modular_delta(after.vision_time_us, before.vision_time_us);
    const auto elapsed = modular_delta(query, before.vision_time_us);
    if (total <= 0 || elapsed < 0 || elapsed > total) {
      continue;
    }

    const auto alpha = static_cast<double>(elapsed) / static_cast<double>(total);
    GimbalV3Pose pose{
      before.state.pose_epoch, query, before.state.attitude.slerp(alpha, after.state.attitude)};
    const auto two_pi = 2.0 * std::acos(-1.0);
    pose.yaw_rad = std::remainder(
      before.state.yaw_rad +
        std::remainder(after.state.yaw_rad - before.state.yaw_rad, two_pi) * alpha,
      two_pi);
    pose.pitch_down_rad = before.state.pitch_down_rad +
      (after.state.pitch_down_rad - before.state.pitch_down_rad) * alpha;
    pose.yaw_rate_rad_s = before.state.yaw_rate_rad_s +
      (after.state.yaw_rate_rad_s - before.state.yaw_rate_rad_s) * alpha;
    pose.pitch_down_rate_rad_s = before.state.pitch_down_rate_rad_s +
      (after.state.pitch_down_rate_rad_s - before.state.pitch_down_rate_rad_s) * alpha;
    pose.received_at = after.received_at;
    pose.clock_generation = clock_sync_generation();
    return pose;
  }
  return std::nullopt;
}

std::optional<protocol::GimbalState> GimbalV3Link::latest_state() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return latest_state_;
}

std::optional<GimbalV3StateSample> GimbalV3Link::latest_state_sample() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return latest_state_sample_;
}

std::optional<protocol::ControlTelemetry> GimbalV3Link::latest_telemetry() const
{
  std::lock_guard<std::mutex> lock(telemetry_mutex_);
  return latest_telemetry_;
}

std::optional<GimbalV3TelemetrySample> GimbalV3Link::latest_telemetry_sample() const
{
  std::lock_guard<std::mutex> lock(telemetry_mutex_);
  return latest_telemetry_sample_;
}

bool GimbalV3Link::state_fresh() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return latest_state_ &&
         std::chrono::steady_clock::now() - latest_state_received_ < kStateFreshness;
}

bool GimbalV3Link::clock_sync_valid() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.valid(vision_now_us());
}

std::uint64_t GimbalV3Link::clock_sync_generation() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.generation();
}

std::int64_t GimbalV3Link::clock_sync_remaining_us() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.remaining_validity_us(vision_now_us());
}

std::optional<std::uint32_t> GimbalV3Link::ec_time_for(const std::uint32_t vision_time_us) const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  if (!clock_sync_.valid(vision_now_us())) {
    return std::nullopt;
  }
  return clock_sync_.vision_to_ec(vision_time_us);
}

double GimbalV3Link::clock_offset_us() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.valid(vision_now_us()) ? clock_sync_.offset_us() : 0.0;
}

double GimbalV3Link::clock_rtt_us() const
{
  std::lock_guard<std::mutex> lock(sync_mutex_);
  return clock_sync_.valid(vision_now_us()) ? clock_sync_.round_trip_us() : 0.0;
}

GimbalV3LinkCounters GimbalV3Link::counters() const
{
  std::lock_guard<std::mutex> lock(counters_mutex_);
  return counters_;
}

void GimbalV3Link::refresh_parser_counters()
{
  std::lock_guard<std::mutex> lock(counters_mutex_);
  counters_.parser_crc_errors = parser_.crc_errors;
  counters_.parser_length_errors = parser_.length_errors;
  counters_.parser_version_errors = parser_.version_errors;
  counters_.parser_tail_errors = parser_.tail_errors;
}

void GimbalV3Link::record_error(const std::string & error, bool write_error)
{
  std::lock_guard<std::mutex> lock(counters_mutex_);
  counters_.last_error = error;
  if (write_error) {
    ++counters_.write_errors;
  } else {
    ++counters_.read_errors;
  }
}

}  // namespace io
}  // namespace sf2
