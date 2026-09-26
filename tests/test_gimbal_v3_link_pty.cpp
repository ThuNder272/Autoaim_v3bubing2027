#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <pty.h>
#include <signal.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <iterator>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "gimbal_v3_wire.h"
#include "io/gimbal_v3_link.hpp"
#include "protocol/gimbal_v3.hpp"

namespace
{

using namespace std::chrono_literals;

std::uint32_t vision_now_us()
{
  return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count());
}

template<typename Predicate>
bool wait_until(Predicate predicate, std::chrono::milliseconds timeout = 750ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(2ms);
  }
  return predicate();
}

void write_all(int fd, std::span<const std::uint8_t> bytes)
{
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const auto written = ::write(fd, bytes.data() + offset, bytes.size() - offset);
    if (written <= 0) {
      throw std::runtime_error("PTY write failed");
    }
    offset += static_cast<std::size_t>(written);
  }
}

std::optional<gimbal_v3_frame_t> read_frame(int fd)
{
  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto deadline = std::chrono::steady_clock::now() + 750ms;
  while (std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    if (::poll(&descriptor, 1, 20) <= 0) {
      continue;
    }
    std::array<std::uint8_t, 64> bytes{};
    const auto count = ::read(fd, bytes.data(), bytes.size());
    for (ssize_t index = 0; index < count; ++index) {
      gimbal_v3_frame_t frame{};
      if (gimbal_v3_parser_feed_byte(&parser, bytes[static_cast<std::size_t>(index)], &frame)) {
        return frame;
      }
    }
  }
  return std::nullopt;
}

// Backpressure fixtures fill tens of kilobytes with non-frame bytes. Drain
// those in bulk so test-side 64-byte syscalls do not consume the production
// sender's deliberately strict 4 ms write budget. Keep the real deadline and
// parser, and ignore periodic sync requests while waiting for the reference.
std::optional<gimbal_v3_frame_t> drain_reference(int fd)
{
  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto deadline = std::chrono::steady_clock::now() + 750ms;
  while (std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    if (::poll(&descriptor, 1, 10) <= 0) continue;
    std::array<std::uint8_t, 4096> bytes{};
    const auto count = ::read(fd, bytes.data(), bytes.size());
    for (ssize_t i = 0; i < count; ++i) {
      gimbal_v3_frame_t frame{};
      if (gimbal_v3_parser_feed_byte(&parser, bytes[static_cast<std::size_t>(i)], &frame) &&
          frame.message_type == GIMBAL_V3_MSG_REFERENCE) return frame;
    }
  }
  return std::nullopt;
}

std::size_t open_fd_count()
{
  return static_cast<std::size_t>(std::distance(
    std::filesystem::directory_iterator("/proc/self/fd"),
    std::filesystem::directory_iterator{}));
}

std::int32_t modular_delta(std::uint32_t later, std::uint32_t earlier)
{
  return static_cast<std::int32_t>(later - earlier);
}

std::size_t fill_pty_output(int slave_fd)
{
  const auto flags = ::fcntl(slave_fd, F_GETFL, 0);
  if (flags < 0 || ::fcntl(slave_fd, F_SETFL, flags | O_NONBLOCK) != 0) {
    throw std::runtime_error("failed to make PTY slave non-blocking");
  }
  std::array<std::uint8_t, 1024> filler{};
  std::size_t filled = 0;
  while (true) {
    const auto written = ::write(slave_fd, filler.data(), filler.size());
    if (written > 0) {
      filled += static_cast<std::size_t>(written);
      continue;
    }
    if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      std::uint8_t byte = 0;
      while (true) {
        const auto final_write = ::write(slave_fd, &byte, 1);
        if (final_write == 1) {
          ++filled;
          continue;
        }
        if (final_write < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
          return filled;
        }
        throw std::runtime_error("failed while finishing PTY output queue fill");
      }
    }
    throw std::runtime_error("failed while filling PTY output queue");
  }
}

void do_nothing_signal_handler(int) {}

class SignalHandlerGuard
{
public:
  explicit SignalHandlerGuard(int signal) : signal_(signal)
  {
    struct sigaction action{};
    action.sa_handler = do_nothing_signal_handler;
    ::sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    if (::sigaction(signal_, &action, &previous_) != 0) {
      throw std::runtime_error("failed to install test signal handler");
    }
  }

  ~SignalHandlerGuard() { ::sigaction(signal_, &previous_, nullptr); }

  SignalHandlerGuard(const SignalHandlerGuard &) = delete;
  SignalHandlerGuard & operator=(const SignalHandlerGuard &) = delete;

private:
  int signal_;
  struct sigaction previous_{};
};

bool synchronize_link(
  int master_fd, sf2::io::GimbalV3Link & link, std::int32_t ec_offset_us = 1000)
{
  const auto request_frame = read_frame(master_fd);
  if (!request_frame || request_frame->message_type != GIMBAL_V3_MSG_SYNC_REQUEST) {
    return false;
  }
  const auto request = sf2::protocol::decode_sync_request(
    std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
  if (!request) {
    return false;
  }
  const auto modular_offset = static_cast<std::uint32_t>(ec_offset_us);
  const sf2::protocol::SyncResponse response{
    request->sync_id, request->t1_vision_us, request->t1_vision_us + modular_offset,
    vision_now_us() + modular_offset};
  const auto response_bytes = sf2::protocol::encode_sync_response(
    response, 1, response.t3_ec_send_us);
  if (response_bytes.empty()) {
    return false;
  }
  write_all(master_fd, response_bytes);
  return wait_until([&] { return link.clock_sync_valid(); });
}

class GimbalV3LinkPtyTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char slave_name[128]{};
    ASSERT_EQ(::openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr), 0);
    link_ = std::make_unique<sf2::io::GimbalV3Link>(slave_name, 115200);
  }

  void TearDown() override
  {
    link_.reset();
    if (master_fd_ >= 0) {
      ::close(master_fd_);
    }
    if (slave_fd_ >= 0) {
      ::close(slave_fd_);
    }
  }

  int master_fd_ = -1;
  int slave_fd_ = -1;
  std::unique_ptr<sf2::io::GimbalV3Link> link_;
};

TEST_F(GimbalV3LinkPtyTest, TransmitsReferenceThenInterpolatesSynchronizedState)
{
  // A link that treats EC timestamps as vision timestamps or accepts a bad frame cannot
  // produce this mid-point pose from a fragmented, real PTY byte stream.
  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 9;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.yaw_rad = 0.10;
  const auto image_time = vision_now_us();
  ASSERT_TRUE(link_->send(reference, image_time));

  std::atomic<bool> fake_ec_ok{false};
  std::atomic<std::uint16_t> sent_sequence{0};
  std::jthread fake_ec([&] {
    const auto reference_frame = read_frame(master_fd_);
    if (!reference_frame || reference_frame->size != GIMBAL_V3_REFERENCE_FRAME_SIZE
        || reference_frame->message_type != GIMBAL_V3_MSG_REFERENCE) return;
    const auto decoded_reference = sf2::protocol::decode_reference(
      std::span<const std::uint8_t>(reference_frame->bytes, reference_frame->size));
    if (!decoded_reference || decoded_reference->time_sync_valid) return;
    sent_sequence.store(reference_frame->sequence);
    const auto sync_request = read_frame(master_fd_);
    if (!sync_request || sync_request->message_type != GIMBAL_V3_MSG_SYNC_REQUEST) return;
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(sync_request->bytes, sync_request->size));
    if (!request) return;
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    const auto response_bytes = sf2::protocol::encode_sync_response(response, 3, response.t3_ec_send_us);
    if (response_bytes.empty()) return;
    write_all(master_fd_, response_bytes);
    if (!wait_until([&] { return link_->clock_sync_valid(); })) return;
    sf2::protocol::GimbalState before;
    before.pose_epoch = 9;
    before.attitude_valid = true;
    before.yaw_rad = 0.10;
    before.last_command_sequence = sent_sequence.load();
    sf2::protocol::GimbalState after = before;
    after.yaw_rad = 0.20;
    const auto before_bytes = sf2::protocol::encode_state(before, 10, image_time + 1000u - 100000u);
    const auto after_bytes = sf2::protocol::encode_state(after, 11, image_time + 1000u + 100000u);
    if (before_bytes.empty() || after_bytes.empty()) return;
    write_all(master_fd_, std::span<const std::uint8_t>(before_bytes.data(), 17));
    write_all(master_fd_, std::span<const std::uint8_t>(before_bytes.data() + 17, before_bytes.size() - 17));
    write_all(master_fd_, after_bytes);
    fake_ec_ok.store(true);
  });
  ASSERT_TRUE(wait_until([&] { return link_->clock_sync_valid(); }));
  ASSERT_TRUE(wait_until([&] { return link_->pose_at(image_time).has_value(); }));
  const auto pose = link_->pose_at(image_time);
  fake_ec.join();
  ASSERT_TRUE(fake_ec_ok.load());
  const auto counters = link_->counters();
  EXPECT_EQ(counters.last_reference_sequence, sent_sequence.load());
  EXPECT_EQ(counters.last_reference_bytes.size(), GIMBAL_V3_REFERENCE_FRAME_SIZE);
  ASSERT_TRUE(pose.has_value());
  EXPECT_NEAR(pose->yaw_rad, 0.15, 1e-3);
  ASSERT_TRUE(link_->latest_state().has_value());
  EXPECT_EQ(link_->latest_state()->last_command_sequence, sent_sequence.load());
}

TEST_F(GimbalV3LinkPtyTest, SendsTenInitialSyncRequestsAtHundredMillisecondCadence)
{
  // Scheduling the tenth exchange at the one-second cadence leaves a newly opened
  // link unsynchronized for too long.  This observes the actual PTY traffic.
  std::chrono::steady_clock::time_point ninth;
  for (std::uint16_t count = 0; count < 10; ++count) {
    const auto frame = read_frame(master_fd_);
    ASSERT_TRUE(frame.has_value());
    ASSERT_EQ(frame->message_type, GIMBAL_V3_MSG_SYNC_REQUEST);
    if (count == 8) {
      ninth = std::chrono::steady_clock::now();
    }
  }
  EXPECT_LT(std::chrono::steady_clock::now() - ninth, 300ms);
}

TEST_F(GimbalV3LinkPtyTest, RejectsDuplicateReorderedAndCrossEpochStateHistoryAcrossSequenceWrap)
{
  const auto request_frame = read_frame(master_fd_);
  ASSERT_TRUE(request_frame.has_value());
  ASSERT_EQ(request_frame->message_type, GIMBAL_V3_MSG_SYNC_REQUEST);
  const auto request = sf2::protocol::decode_sync_request(
    std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
  ASSERT_TRUE(request.has_value());
  const sf2::protocol::SyncResponse response{
    request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
    vision_now_us() + 1000u};
  const auto response_bytes = sf2::protocol::encode_sync_response(response, 1, response.t3_ec_send_us);
  ASSERT_FALSE(response_bytes.empty());
  write_all(master_fd_, response_bytes);
  ASSERT_TRUE(wait_until([&] { return link_->clock_sync_valid(); }));

  sf2::protocol::GimbalState first;
  first.pose_epoch = 4;
  first.attitude_valid = true;
  first.yaw_rad = 0.1;
  sf2::protocol::GimbalState next = first;
  next.pose_epoch = 5;
  next.yaw_rad = 0.2;
  sf2::protocol::GimbalState duplicate = next;
  duplicate.yaw_rad = 1.2;
  duplicate.status_flags = 1u << 7;  // FIRE_OUTPUT must remain auditable when rejected.
  sf2::protocol::GimbalState reordered = first;
  reordered.status_flags = 1u << 8;  // POSE_EPOCH_MISMATCH.
  sf2::protocol::GimbalState invalid = next;
  invalid.attitude_valid = false;
  const auto base_ec = vision_now_us() + 1000u;
  const auto first_bytes = sf2::protocol::encode_state(first, 0xFFFFu, base_ec);
  const auto next_bytes = sf2::protocol::encode_state(next, 0u, base_ec + 200u);
  const auto duplicate_bytes = sf2::protocol::encode_state(duplicate, 0u, base_ec + 400u);
  const auto reordered_bytes = sf2::protocol::encode_state(reordered, 0xFFFEu, base_ec + 600u);
  const auto invalid_bytes = sf2::protocol::encode_state(invalid, 1u, base_ec + 800u);
  ASSERT_FALSE(first_bytes.empty());
  ASSERT_FALSE(next_bytes.empty());
  ASSERT_FALSE(duplicate_bytes.empty());
  ASSERT_FALSE(reordered_bytes.empty());
  ASSERT_FALSE(invalid_bytes.empty());
  write_all(master_fd_, first_bytes);
  write_all(master_fd_, next_bytes);
  write_all(master_fd_, duplicate_bytes);
  write_all(master_fd_, reordered_bytes);
  write_all(master_fd_, invalid_bytes);

  ASSERT_TRUE(wait_until([&] { return link_->latest_state().has_value(); }));
  EXPECT_TRUE(link_->state_fresh());
  EXPECT_FALSE(link_->pose_at(base_ec - 1000u + 100u).has_value());
  ASSERT_TRUE(link_->latest_state().has_value());
  EXPECT_EQ(link_->latest_state()->pose_epoch, 5u);
  EXPECT_NEAR(link_->latest_state()->yaw_rad, 0.2, 1e-6);
  ASSERT_TRUE(wait_until([&] {
    const auto counters = link_->counters();
    return counters.duplicate_state_frames == 1 && counters.reordered_state_frames == 1 &&
           counters.decode_invalid_state_frames == 1;
  }));
  EXPECT_EQ(link_->counters().state_frames, 2u);
  std::this_thread::sleep_for(120ms);
  EXPECT_FALSE(link_->state_fresh());
}

TEST_F(GimbalV3LinkPtyTest, StoppingReaderFreezesAcceptedAndRejectedAuditCounters)
{
  const auto request_frame = read_frame(master_fd_);
  ASSERT_TRUE(request_frame.has_value());
  const auto request = sf2::protocol::decode_sync_request(
    std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
  ASSERT_TRUE(request.has_value());
  const sf2::protocol::SyncResponse response{
    request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
    vision_now_us() + 1000u};
  write_all(master_fd_, sf2::protocol::encode_sync_response(response, 1, response.t3_ec_send_us));
  ASSERT_TRUE(wait_until([&] { return link_->clock_sync_valid(); }));

  sf2::protocol::GimbalState state;
  state.pose_epoch = 7;
  state.attitude_valid = true;
  const auto base_ec = vision_now_us() + 1000u;
  write_all(master_fd_, sf2::protocol::encode_state(state, 10, base_ec));
  ASSERT_TRUE(wait_until([&] { return link_->counters().state_frames == 1; }));
  link_->stop_reader();
  const auto frozen = link_->counters();
  state.status_flags = 1u << 7;
  write_all(master_fd_, sf2::protocol::encode_state(state, 10, base_ec + 1000u));
  write_all(master_fd_, sf2::protocol::encode_state(state, 11, base_ec + 2000u));
  EXPECT_EQ(link_->counters().state_frames, frozen.state_frames);
  EXPECT_EQ(link_->counters().duplicate_state_frames, frozen.duplicate_state_frames);
  ASSERT_TRUE(link_->latest_state_sample().has_value());
  EXPECT_EQ(link_->latest_state_sample()->sequence, 10u);
}

TEST_F(GimbalV3LinkPtyTest, UnsafePresyncAndPostLockUnsyncedStatesRemainAuditable)
{
  sf2::protocol::GimbalState state;
  state.pose_epoch = 7;
  state.attitude_valid = true;
  const auto base_ec = vision_now_us() + 1000u;
  write_all(master_fd_, sf2::protocol::encode_state(state, 1, base_ec));
  state.status_flags = 1u << 7;  // FIRE_OUTPUT before the first sync exchange.
  write_all(master_fd_, sf2::protocol::encode_state(state, 2, base_ec + 10000u));
  ASSERT_TRUE(wait_until([&] { return link_->counters().invalid_state_frames >= 2; }));
  EXPECT_EQ(link_->counters().state_frames, 0u);
  EXPECT_EQ(link_->counters().post_lock_unsynced_state_frames, 0u);
  EXPECT_EQ(link_->counters().unsafe_rejected_state_frames, 1u);

  ASSERT_TRUE(synchronize_link(master_fd_, *link_));
  state.status_flags = 0;
  write_all(master_fd_, sf2::protocol::encode_state(state, 3, base_ec + 20000u));
  ASSERT_TRUE(wait_until([&] { return link_->counters().state_frames == 1; }));
  ASSERT_TRUE(wait_until([&] { return !link_->clock_sync_valid(); }, 2300ms));

  state.status_flags = 1u << 8;  // POSE_EPOCH_MISMATCH after sync expiry.
  write_all(master_fd_, sf2::protocol::encode_state(state, 4, base_ec + 30000u));
  ASSERT_TRUE(wait_until([&] {
    return link_->counters().post_lock_unsynced_state_frames == 1;
  }));
  EXPECT_EQ(link_->counters().unsafe_rejected_state_frames, 2u);
  EXPECT_EQ(link_->counters().state_frames, 1u);
  ASSERT_TRUE(link_->latest_state_sample().has_value());
  EXPECT_EQ(link_->latest_state_sample()->sequence, 3u);
}

TEST_F(GimbalV3LinkPtyTest, RejectsPoseLookupAfterStateHistoryExpires)
{
  // Losing the state stream must invalidate pose lookup even when two old samples
  // still bracket the requested image timestamp.
  const auto request_frame = read_frame(master_fd_);
  ASSERT_TRUE(request_frame.has_value());
  const auto request = sf2::protocol::decode_sync_request(
    std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
  ASSERT_TRUE(request.has_value());
  const sf2::protocol::SyncResponse response{
    request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
    vision_now_us() + 1000u};
  write_all(master_fd_, sf2::protocol::encode_sync_response(response, 1, response.t3_ec_send_us));
  ASSERT_TRUE(wait_until([&] { return link_->clock_sync_valid(); }));

  sf2::protocol::GimbalState before;
  before.pose_epoch = 8;
  before.attitude_valid = true;
  before.yaw_rad = 0.1;
  auto after = before;
  after.yaw_rad = 0.2;
  const auto query_time = vision_now_us();
  write_all(master_fd_, sf2::protocol::encode_state(before, 100, query_time + 1000u - 50000u));
  write_all(master_fd_, sf2::protocol::encode_state(after, 101, query_time + 1000u + 50000u));

  ASSERT_TRUE(wait_until([&] { return link_->pose_at(query_time).has_value(); }));
  std::this_thread::sleep_for(120ms);
  ASSERT_FALSE(link_->state_fresh());
  EXPECT_FALSE(link_->pose_at(query_time).has_value());
}

TEST_F(GimbalV3LinkPtyTest, NormalizesYawWhileInterpolatingAcrossPiBoundary)
{
  // The shortest interpolation from +3.13 to -3.13 crosses +pi.  A 75%
  // sample must be represented back in the protocol's principal yaw range.
  const auto request_frame = read_frame(master_fd_);
  ASSERT_TRUE(request_frame.has_value());
  const auto request = sf2::protocol::decode_sync_request(
    std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
  ASSERT_TRUE(request.has_value());
  const sf2::protocol::SyncResponse response{
    request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
    vision_now_us() + 1000u};
  write_all(master_fd_, sf2::protocol::encode_sync_response(response, 1, response.t3_ec_send_us));
  ASSERT_TRUE(wait_until([&] { return link_->clock_sync_valid(); }));

  sf2::protocol::GimbalState before;
  before.pose_epoch = 3;
  before.attitude_valid = true;
  before.yaw_rad = 3.13;
  auto after = before;
  after.yaw_rad = -3.13;
  const auto query_time = vision_now_us();
  write_all(master_fd_, sf2::protocol::encode_state(before, 200, query_time + 1000u - 75000u));
  write_all(master_fd_, sf2::protocol::encode_state(after, 201, query_time + 1000u + 25000u));

  ASSERT_TRUE(wait_until([&] { return link_->pose_at(query_time).has_value(); }));
  const auto pose = link_->pose_at(query_time);
  ASSERT_TRUE(pose.has_value());
  EXPECT_NEAR(pose->yaw_rad, -3.1358, 2e-3);
}

TEST(GimbalV3LinkResourceTest, UnsupportedBaudDoesNotLeakOpenedDevice)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  const auto before = open_fd_count();

  EXPECT_THROW(sf2::io::GimbalV3Link(slave_name, 12345), std::invalid_argument);
  EXPECT_EQ(open_fd_count(), before);

  ::close(slave_fd);
  ::close(master_fd);
}

TEST_F(GimbalV3LinkPtyTest, RateLimitsReferencesAndLogsExactSuccessfulFrames)
{
  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 4;
  reference.control_enable = true;
  const auto image_time = vision_now_us();

  ASSERT_TRUE(link_->send(reference, image_time));
  EXPECT_FALSE(link_->send(reference, image_time));
  auto first = read_frame(master_fd_);
  ASSERT_TRUE(first.has_value());
  ASSERT_EQ(first->message_type, GIMBAL_V3_MSG_REFERENCE);
  EXPECT_EQ(first->sequence, 0u);
  const std::vector<std::uint8_t> first_bytes(first->bytes, first->bytes + first->size);
  auto counters = link_->counters();
  EXPECT_EQ(counters.reference_frames, 1u);
  EXPECT_EQ(counters.rate_limited_references, 1u);
  EXPECT_EQ(counters.last_reference_sequence, 0u);
  EXPECT_EQ(counters.last_reference_bytes, first_bytes);

  std::this_thread::sleep_for(11ms);
  ASSERT_TRUE(link_->send(reference, image_time));
  auto second = read_frame(master_fd_);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->message_type, GIMBAL_V3_MSG_REFERENCE);
  EXPECT_EQ(second->sequence, 1u);
  counters = link_->counters();
  EXPECT_EQ(counters.reference_frames, 2u);
  EXPECT_EQ(counters.last_reference_sequence, 1u);
}

TEST_F(GimbalV3LinkPtyTest, AppliesFreshClockMappingWithoutInventingDerivativeValidity)
{
  const auto image_time = vision_now_us();
  ASSERT_TRUE(synchronize_link(master_fd_, *link_, 15000u));
  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 6;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.velocity_valid = false;
  reference.acceleration_valid = false;
  reference.yaw_rate_rad_s = 1.25;
  reference.yaw_acceleration_rad_s2 = 2.5;

  ASSERT_TRUE(link_->send(reference, image_time));
  const auto frame = read_frame(master_fd_);
  ASSERT_TRUE(frame.has_value());
  ASSERT_EQ(frame->message_type, GIMBAL_V3_MSG_REFERENCE);
  const auto decoded = sf2::protocol::decode_reference(
    std::span<const std::uint8_t>(frame->bytes, frame->size));
  ASSERT_TRUE(decoded.has_value());
  EXPECT_TRUE(decoded->time_sync_valid);
  EXPECT_FALSE(decoded->velocity_valid);
  EXPECT_FALSE(decoded->acceleration_valid);
  EXPECT_NEAR(decoded->yaw_rate_rad_s, 1.25, 1e-6);
  EXPECT_NEAR(decoded->yaw_acceleration_rad_s2, 2.5, 1e-6);
  EXPECT_GT(modular_delta(decoded->reference_time_ec_us, image_time), 8000);
  EXPECT_LT(modular_delta(decoded->reference_time_ec_us, image_time), 16000);
}

TEST_F(GimbalV3LinkPtyTest, UnsyncedTransmissionClearsDerivativeFeedforwardAndFire)
{
  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 6;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;
  reference.velocity_valid = true;
  reference.acceleration_valid = true;
  reference.yaw_rad = 0.4;
  reference.pitch_down_rad = -0.2;
  reference.yaw_rate_rad_s = 1.0;
  reference.pitch_down_rate_rad_s = 0.5;
  reference.yaw_acceleration_rad_s2 = 2.0;
  reference.pitch_down_acceleration_rad_s2 = 1.0;

  ASSERT_TRUE(link_->send(reference, vision_now_us()));
  const auto frame = read_frame(master_fd_);
  ASSERT_TRUE(frame.has_value());
  const auto decoded = sf2::protocol::decode_reference(
    std::span<const std::uint8_t>(frame->bytes, frame->size));
  ASSERT_TRUE(decoded.has_value());
  EXPECT_FALSE(decoded->time_sync_valid);
  EXPECT_FALSE(decoded->fire_request);
  EXPECT_FALSE(decoded->velocity_valid);
  EXPECT_FALSE(decoded->acceleration_valid);
  EXPECT_DOUBLE_EQ(decoded->yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(decoded->pitch_down_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(decoded->yaw_acceleration_rad_s2, 0.0);
  EXPECT_DOUBLE_EQ(decoded->pitch_down_acceleration_rad_s2, 0.0);
  EXPECT_NEAR(decoded->yaw_rad, 0.4, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rad, -0.2, 1e-6);
}

TEST_F(GimbalV3LinkPtyTest, CrcInvalidStateDoesNotPoisonSequenceHistory)
{
  ASSERT_TRUE(synchronize_link(master_fd_, *link_));
  sf2::protocol::GimbalState state;
  state.pose_epoch = 2;
  state.attitude_valid = true;
  state.yaw_rad = 0.4;
  auto bytes = sf2::protocol::encode_state(state, 77, vision_now_us() + 1000u);
  ASSERT_FALSE(bytes.empty());
  bytes[20] ^= 0x01u;
  write_all(master_fd_, bytes);
  ASSERT_TRUE(wait_until([&] { return link_->counters().parser_crc_errors == 1; }));
  EXPECT_FALSE(link_->latest_state().has_value());

  bytes = sf2::protocol::encode_state(state, 77, vision_now_us() + 1000u);
  write_all(master_fd_, bytes);
  ASSERT_TRUE(wait_until([&] { return link_->latest_state().has_value(); }));
  EXPECT_NEAR(link_->latest_state()->yaw_rad, 0.4, 1e-6);
  EXPECT_EQ(link_->counters().state_frames, 1u);
}

TEST_F(GimbalV3LinkPtyTest, CountsStateRejectedForInvalidWireQuaternion)
{
  const gimbal_v3_state_t wire{
    1u, 0u, 0x0002u, 0u, 0u, 0u, 8192, 0, 0, 0,
    0, 0, 0, 0, 0u, 0u};
  std::array<std::uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> bytes{};
  ASSERT_EQ(gimbal_v3_encode_state(bytes.data(), bytes.size(), 1u, 2u, &wire), bytes.size());
  write_all(master_fd_, bytes);

  ASSERT_TRUE(wait_until([&] {
    return link_->counters().invalid_quaternion_frames == 1;
  }));
  EXPECT_EQ(link_->counters().state_frames, 0u);
}

TEST_F(GimbalV3LinkPtyTest, CountsAcceptedStateWithNormalizedButBadWireQuaternion)
{
  ASSERT_TRUE(synchronize_link(master_fd_, *link_));
  sf2::protocol::GimbalState state;
  state.attitude_valid = true;
  state.attitude = Eigen::Quaterniond(0.95, 0.0, 0.0, 0.0);
  const auto bytes = sf2::protocol::encode_state(state, 1u, vision_now_us() + 1000u);
  ASSERT_FALSE(bytes.empty());
  write_all(master_fd_, bytes);

  ASSERT_TRUE(wait_until([&] {
    return link_->counters().invalid_quaternion_frames == 1;
  }));
  ASSERT_TRUE(link_->latest_state().has_value());
  EXPECT_NEAR(link_->latest_state()->attitude.norm(), 1.0, 1e-12);
  EXPECT_NEAR(link_->latest_state()->raw_attitude_norm, 15565.0 / 16384.0, 1e-12);
}

TEST_F(GimbalV3LinkPtyTest, MapsNegativeEcOffsetBackIntoVisionTimeDomain)
{
  ASSERT_TRUE(synchronize_link(master_fd_, *link_, -15000));
  const auto query_time = vision_now_us();
  const auto query_ec_time = query_time - 15000u;
  sf2::protocol::GimbalState before;
  before.pose_epoch = 2;
  before.attitude_valid = true;
  before.yaw_rad = 0.2;
  auto after = before;
  after.yaw_rad = 0.4;
  write_all(master_fd_, sf2::protocol::encode_state(before, 40, query_ec_time - 50000u));
  write_all(master_fd_, sf2::protocol::encode_state(after, 41, query_ec_time + 50000u));

  ASSERT_TRUE(wait_until([&] { return link_->pose_at(query_time).has_value(); }));
  const auto pose = link_->pose_at(query_time);
  ASSERT_TRUE(pose.has_value());
  EXPECT_NEAR(pose->yaw_rad, 0.3, 2e-3);
}

TEST_F(GimbalV3LinkPtyTest, ReassemblesFragmentedTelemetryIntoLatestSample)
{
  sf2::protocol::ControlTelemetry telemetry;
  telemetry.yaw_position_error_rad = 0.12;
  telemetry.pitch_down_output_fraction = -0.25;
  telemetry.control_loop_dt_us = 2000;
  const auto bytes = sf2::protocol::encode_control_telemetry(telemetry, 9, vision_now_us());
  ASSERT_FALSE(bytes.empty());
  write_all(master_fd_, std::span<const std::uint8_t>(bytes.data(), 7));
  write_all(master_fd_, std::span<const std::uint8_t>(bytes.data() + 7, bytes.size() - 7));

  ASSERT_TRUE(wait_until([&] { return link_->latest_telemetry().has_value(); }));
  const auto latest = link_->latest_telemetry();
  ASSERT_TRUE(latest.has_value());
  EXPECT_NEAR(latest->yaw_position_error_rad, 0.12, 1e-6);
  EXPECT_NEAR(latest->pitch_down_output_fraction, -0.25, 1e-6);
  EXPECT_EQ(latest->control_loop_dt_us, 2000u);
  EXPECT_EQ(link_->counters().telemetry_frames, 1u);
  const auto sample = link_->latest_telemetry_sample();
  ASSERT_TRUE(sample.has_value());
  EXPECT_EQ(sample->sequence, 9u);
  EXPECT_EQ(sample->telemetry.control_loop_dt_us, 2000u);
  EXPECT_GT(sample->received_at, std::chrono::steady_clock::time_point::min());

  telemetry.rx_drop_count = 1;
  const auto next_bytes = sf2::protocol::encode_control_telemetry(
    telemetry, 10, vision_now_us());
  ASSERT_FALSE(next_bytes.empty());
  write_all(master_fd_, next_bytes);
  ASSERT_TRUE(wait_until([&] {
    const auto next = link_->latest_telemetry_sample();
    return next && next->sequence == 10;
  }));
  const auto next = link_->latest_telemetry_sample();
  ASSERT_TRUE(next.has_value());
  EXPECT_GT(next->received_at, sample->received_at);
  EXPECT_EQ(next->telemetry.rx_drop_count, 1u);
  EXPECT_EQ(link_->counters().telemetry_frames, 2u);
}

TEST_F(GimbalV3LinkPtyTest, FailedWriteDoesNotAdvanceReferenceLogOrSequence)
{
  ::close(master_fd_);
  master_fd_ = -1;
  ASSERT_TRUE(wait_until([&] { return link_->counters().read_errors == 1; }, 100ms));
  sf2::protocol::GimbalReference reference;
  reference.control_enable = true;
  EXPECT_FALSE(link_->send(reference, vision_now_us()));
  const auto counters = link_->counters();
  EXPECT_EQ(counters.write_errors, 1u);
  EXPECT_EQ(counters.reference_frames, 0u);
  EXPECT_TRUE(counters.last_reference_bytes.empty());
}

TEST_F(GimbalV3LinkPtyTest, CompletesNonBlockingWriteAfterPtyBackpressureClears)
{
  ASSERT_GT(fill_pty_output(slave_fd_), 0u);

  std::optional<gimbal_v3_frame_t> received;
  std::thread drain([&] {
    std::this_thread::sleep_for(1ms);
    received = drain_reference(master_fd_);
  });
  sf2::protocol::GimbalReference reference;
  reference.control_enable = true;
  const auto sent = link_->send(reference, vision_now_us());
  drain.join();

  ASSERT_TRUE(sent);
  ASSERT_TRUE(received.has_value());
  EXPECT_EQ(received->message_type, GIMBAL_V3_MSG_REFERENCE);
  EXPECT_FALSE(link_->send(reference, vision_now_us()));
  EXPECT_EQ(link_->counters().reference_frames, 1u);
  EXPECT_EQ(link_->counters().rate_limited_references, 1u);
  EXPECT_EQ(link_->counters().write_errors, 0u);
}

TEST_F(GimbalV3LinkPtyTest, RetriesPollInterruptedBySignalAndCompletesWrite)
{
  ASSERT_GT(fill_pty_output(slave_fd_), 0u);
  SignalHandlerGuard signal_handler(SIGUSR1);
  const auto sending_thread = ::pthread_self();
  std::atomic<int> signal_result{-1};
  std::optional<gimbal_v3_frame_t> received;
  std::jthread interrupt_and_drain([&] {
    std::this_thread::sleep_for(1ms);
    signal_result.store(::pthread_kill(sending_thread, SIGUSR1));
    std::this_thread::sleep_for(1ms);
    received = drain_reference(master_fd_);
  });

  sf2::protocol::GimbalReference reference;
  reference.control_enable = true;
  const auto sent = link_->send(reference, vision_now_us());
  interrupt_and_drain.join();

  ASSERT_EQ(signal_result.load(), 0);
  ASSERT_TRUE(sent);
  ASSERT_TRUE(received.has_value());
  EXPECT_EQ(received->message_type, GIMBAL_V3_MSG_REFERENCE);
  EXPECT_EQ(link_->counters().write_errors, 0u);
}

TEST_F(GimbalV3LinkPtyTest, ReferenceWriteDeadlineRemainsBelowPublisherPeriod)
{
  ASSERT_GT(fill_pty_output(slave_fd_), 0u);
  SignalHandlerGuard signal_handler(SIGUSR1);
  const auto sending_thread = ::pthread_self();
  std::atomic<bool> stop_signals{false};
  std::jthread interrupter([&] {
    while (!stop_signals.load()) {
      std::this_thread::sleep_for(2ms);
      ::pthread_kill(sending_thread, SIGUSR1);
    }
  });

  sf2::protocol::GimbalReference reference;
  reference.control_enable = true;
  const auto started = std::chrono::steady_clock::now();
  const auto sent = link_->send(reference, vision_now_us());
  const auto elapsed = std::chrono::steady_clock::now() - started;
  stop_signals.store(true);
  interrupter.join();
  ::close(master_fd_);
  master_fd_ = -1;

  EXPECT_LT(elapsed, 10ms);
  if (sent) {
    EXPECT_EQ(link_->counters().reference_frames, 1u);
    EXPECT_EQ(link_->counters().write_errors, 0u);
  } else {
    EXPECT_EQ(link_->counters().reference_frames, 0u);
    EXPECT_EQ(link_->counters().write_errors, 1u);
  }
}

TEST(GimbalV3LinkResourceTest, ClosesOwnedDeviceFdOnDestruction)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  const auto before = open_fd_count();
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    EXPECT_EQ(open_fd_count(), before + 1u);
  }
  EXPECT_EQ(open_fd_count(), before);
  ::close(slave_fd);
  ::close(master_fd);
}

}  // namespace
