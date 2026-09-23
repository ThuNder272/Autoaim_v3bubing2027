#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "V3AimControl.h"
#include "gimbal_v3_wire.h"
#include "protocol/gimbal_v3.hpp"

#ifndef V3_EC_SIMULATOR_PATH
#error "V3_EC_SIMULATOR_PATH must name the simulator executable"
#endif

namespace
{

using namespace std::chrono_literals;

constexpr double kPi = 3.14159265358979323846;

double degrees_to_radians(double degrees)
{
  return degrees * kPi / 180.0;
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

class SimulatorProcess
{
public:
  SimulatorProcess()
  {
    char slave_name[128]{};
    if (::openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }

    child_ = ::fork();
    if (child_ < 0) {
      throw std::runtime_error("fork failed");
    }
    if (child_ == 0) {
      ::close(master_fd_);
      ::close(slave_fd_);
      ::execl(
        V3_EC_SIMULATOR_PATH, V3_EC_SIMULATOR_PATH,
        "--port", slave_name,
        "--rate-hz", "100",
        "--yaw-tau-ms", "50",
        "--pitch-tau-ms", "50",
        static_cast<char *>(nullptr));
      _exit(127);
    }
    ::close(slave_fd_);
    slave_fd_ = -1;
    gimbal_v3_parser_init(&parser_);
  }

  ~SimulatorProcess()
  {
    if (child_ > 0) {
      ::kill(child_, SIGTERM);
      ::waitpid(child_, nullptr, 0);
    }
    if (master_fd_ >= 0) {
      ::close(master_fd_);
    }
  }

  SimulatorProcess(const SimulatorProcess &) = delete;
  SimulatorProcess & operator=(const SimulatorProcess &) = delete;

  int fd() const { return master_fd_; }

  std::optional<gimbal_v3_frame_t> read_frame(
    std::chrono::milliseconds timeout = 750ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      pollfd descriptor{master_fd_, POLLIN, 0};
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
      const auto wait_ms = static_cast<int>(std::max<std::int64_t>(1, remaining.count()));
      const auto ready = ::poll(&descriptor, 1, wait_ms);
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      if (ready <= 0) {
        continue;
      }
      std::uint8_t byte = 0;
      if (::read(master_fd_, &byte, 1) != 1) {
        continue;
      }
      gimbal_v3_frame_t frame{};
      if (gimbal_v3_parser_feed_byte(&parser_, byte, &frame)) {
        return frame;
      }
    }
    return std::nullopt;
  }

  sf2::protocol::GimbalState read_state()
  {
    const auto deadline = std::chrono::steady_clock::now() + 750ms;
    while (std::chrono::steady_clock::now() < deadline) {
      const auto frame = read_frame(100ms);
      if (!frame || frame->message_type != GIMBAL_V3_MSG_STATE) {
        continue;
      }
      const auto state = sf2::protocol::decode_state(
        std::span<const std::uint8_t>(frame->bytes, frame->size));
      if (state) {
        return *state;
      }
    }
    throw std::runtime_error("timed out waiting for simulator state");
  }

  sf2::protocol::ControlTelemetry read_telemetry()
  {
    const auto deadline = std::chrono::steady_clock::now() + 750ms;
    while (std::chrono::steady_clock::now() < deadline) {
      const auto frame = read_frame(100ms);
      if (!frame || frame->message_type != GIMBAL_V3_MSG_TELEMETRY) {
        continue;
      }
      const auto telemetry = sf2::protocol::decode_control_telemetry(
        std::span<const std::uint8_t>(frame->bytes, frame->size));
      if (telemetry) {
        return *telemetry;
      }
    }
    throw std::runtime_error("timed out waiting for simulator telemetry");
  }

private:
  int master_fd_ = -1;
  int slave_fd_ = -1;
  pid_t child_ = -1;
  gimbal_v3_parser_t parser_{};
};

std::vector<std::uint8_t> reference_bytes(
  const sf2::protocol::GimbalReference & reference, std::uint16_t sequence)
{
  return sf2::protocol::encode_reference(reference, sequence, sequence * 10000u);
}

sf2::protocol::GimbalState send_and_wait_for_ack(
  SimulatorProcess & simulator,
  const sf2::protocol::GimbalReference & reference,
  std::uint16_t sequence)
{
  const auto bytes = reference_bytes(reference, sequence);
  if (bytes.empty()) {
    throw std::runtime_error("reference encoding failed");
  }
  write_all(simulator.fd(), bytes);
  const auto deadline = std::chrono::steady_clock::now() + 750ms;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto state = simulator.read_state();
    if (state.last_command_sequence == sequence) {
      return state;
    }
  }
  throw std::runtime_error("timed out waiting for command acknowledgement");
}

sf2::protocol::GimbalState wait_for_ack(
  SimulatorProcess & simulator, std::uint16_t sequence)
{
  const auto deadline = std::chrono::steady_clock::now() + 750ms;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto state = simulator.read_state();
    if (state.last_command_sequence == sequence) {
      return state;
    }
  }
  throw std::runtime_error("timed out waiting for command acknowledgement");
}

sf2::protocol::GimbalState run_tracking_steps(
  SimulatorProcess & simulator,
  const sf2::protocol::GimbalReference & reference,
  std::uint16_t & sequence,
  std::size_t steps)
{
  sf2::protocol::GimbalState state;
  for (std::size_t step = 0; step < steps; ++step) {
    state = send_and_wait_for_ack(simulator, reference, sequence++);
  }
  return state;
}

TEST(V3EndToEndPty, TracksFiveDegreeAbsoluteReferenceThenEntersWatchdogHold)
{
  SimulatorProcess simulator;
  auto state = simulator.read_state();
  ASSERT_EQ(state.pose_epoch, 1u);

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;
  reference.yaw_rad = degrees_to_radians(5.0);

  std::uint16_t next_sequence = 0;
  state = run_tracking_steps(simulator, reference, next_sequence, 100);
  const auto sent_sequence = static_cast<std::uint16_t>(next_sequence - 1u);

  EXPECT_EQ(state.last_command_sequence, sent_sequence);
  EXPECT_NEAR(state.yaw_rad, degrees_to_radians(5.0), degrees_to_radians(0.5));
  EXPECT_NEAR(state.pitch_down_rad, 0.0, degrees_to_radians(0.1));
  EXPECT_FALSE(state.status_flags & V3_STATUS_WATCHDOG_HOLD);

  while (state.command_age_ms <= 50u) {
    EXPECT_FALSE(state.status_flags & V3_STATUS_WATCHDOG_HOLD);
    state = simulator.read_state();
  }

  EXPECT_TRUE(state.status_flags & V3_STATUS_WATCHDOG_HOLD);
  EXPECT_FALSE(state.status_flags & V3_STATUS_FIRE_OUTPUT);
}

TEST(V3EndToEndPty, RejectsCorruptReferenceWithoutRefreshingCommand)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.yaw_rad = degrees_to_radians(5.0);
  auto state = send_and_wait_for_ack(simulator, reference, 10);

  reference.yaw_rad = degrees_to_radians(-5.0);
  auto corrupt = reference_bytes(reference, 11);
  ASSERT_FALSE(corrupt.empty());
  corrupt[20] ^= 0x01u;
  write_all(simulator.fd(), corrupt);

  do {
    state = simulator.read_state();
  } while (state.command_age_ms < 20u);
  EXPECT_EQ(state.last_command_sequence, 10u);
  EXPECT_GT(state.yaw_rad, degrees_to_radians(-1.0));

  const auto telemetry = simulator.read_telemetry();
  EXPECT_EQ(telemetry.rx_crc_error_count, 1u);

  state = send_and_wait_for_ack(simulator, reference, 11);
  EXPECT_EQ(state.last_command_sequence, 11u);
}

TEST(V3EndToEndPty, CrossEpochReferenceForcesHoldAndDisablesFire)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;
  reference.time_sync_valid = false;
  auto state = send_and_wait_for_ack(simulator, reference, 4);

  reference.pose_epoch = 2;
  reference.yaw_rad = degrees_to_radians(20.0);
  write_all(simulator.fd(), reference_bytes(reference, 5));
  do {
    state = simulator.read_state();
  } while ((state.status_flags & V3_STATUS_POSE_EPOCH_MISMATCH) == 0u);

  EXPECT_EQ(state.control_mode, GIMBAL_V3_CONTROL_MODE_AUTO_HOLD);
  EXPECT_EQ(state.last_command_sequence, 4u);
  EXPECT_TRUE(state.status_flags & V3_STATUS_POSE_EPOCH_MISMATCH);
  EXPECT_FALSE(state.status_flags & V3_STATUS_FIRE_OUTPUT);
}

TEST(V3EndToEndPty, UsesPositiveShortestPathAcrossYawWrap)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.yaw_rad = degrees_to_radians(179.0);
  std::uint16_t sequence = 0;
  sf2::protocol::GimbalState state;
  for (std::size_t step = 0; step < 300; ++step) {
    state = run_tracking_steps(simulator, reference, sequence, 1);
    if (state.yaw_rad > degrees_to_radians(178.0)) {
      break;
    }
  }
  ASSERT_GT(state.yaw_rad, degrees_to_radians(178.0));
  ASSERT_LT(state.yaw_rad, kPi);

  reference.yaw_rad = degrees_to_radians(-179.0);
  state = send_and_wait_for_ack(simulator, reference, sequence++);
  const auto telemetry = simulator.read_telemetry();

  EXPECT_GT(telemetry.yaw_position_error_rad, 0.0);
  EXPECT_LT(telemetry.yaw_position_error_rad, degrees_to_radians(5.0));
  EXPECT_GT(telemetry.yaw_rate_reference_rad_s, 0.0);
}

TEST(V3EndToEndPty, ReassemblesFragmentedReferenceWrites)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.pitch_down_rad = degrees_to_radians(3.0);
  const auto bytes = reference_bytes(reference, 21);
  ASSERT_FALSE(bytes.empty());
  write_all(simulator.fd(), std::span<const std::uint8_t>(bytes.data(), 1));
  write_all(simulator.fd(), std::span<const std::uint8_t>(bytes.data() + 1, 12));
  write_all(
    simulator.fd(),
    std::span<const std::uint8_t>(bytes.data() + 13, bytes.size() - 13));

  auto state = wait_for_ack(simulator, 21);
  std::uint16_t sequence = 22;
  state = run_tracking_steps(simulator, reference, sequence, 10);
  EXPECT_EQ(state.last_command_sequence, 31u);
  EXPECT_GT(state.pitch_down_rad, 0.0);
}

TEST(V3EndToEndPty, ReportsSequenceLossAndExecutesNewestCommand)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  send_and_wait_for_ack(simulator, reference, 100);
  reference.yaw_rad = degrees_to_radians(4.0);
  const auto state = send_and_wait_for_ack(simulator, reference, 102);

  EXPECT_EQ(state.last_command_sequence, 102u);
  EXPECT_TRUE(state.status_flags & V3_STATUS_SEQUENCE_FAULT);
  const auto telemetry = simulator.read_telemetry();
  EXPECT_EQ(telemetry.rx_drop_count, 1u);
}

TEST(V3EndToEndPty, TargetInvalidHoldsMeasuredNonzeroAttitude)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.yaw_rad = degrees_to_radians(8.0);
  std::uint16_t sequence = 0;
  auto state = run_tracking_steps(simulator, reference, sequence, 100);
  const auto loss_yaw = state.yaw_rad;
  ASSERT_GT(loss_yaw, degrees_to_radians(6.0));

  reference.target_valid = false;
  reference.yaw_rad = 0.0;
  state = run_tracking_steps(simulator, reference, sequence, 30);

  EXPECT_EQ(state.control_mode, GIMBAL_V3_CONTROL_MODE_AUTO_HOLD);
  EXPECT_NEAR(state.yaw_rad, loss_yaw, degrees_to_radians(0.5));
  EXPECT_FALSE(state.status_flags & V3_STATUS_FIRE_OUTPUT);
}

TEST(V3EndToEndPty, OnTargetAtNonzeroYawRemainsAtNonzeroYaw)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.yaw_rad = degrees_to_radians(12.0);
  std::uint16_t sequence = 0;
  auto state = run_tracking_steps(simulator, reference, sequence, 120);
  ASSERT_NEAR(state.yaw_rad, reference.yaw_rad, degrees_to_radians(0.75));

  state = run_tracking_steps(simulator, reference, sequence, 50);
  EXPECT_NEAR(state.yaw_rad, reference.yaw_rad, degrees_to_radians(0.5));
  EXPECT_GT(state.yaw_rad, degrees_to_radians(10.0));
}

TEST(V3EndToEndPty, AnswersTimeSyncWithEcReceiveAndSendTimes)
{
  SimulatorProcess simulator;
  simulator.read_state();

  const sf2::protocol::SyncRequest request{37, 123456u};
  const auto bytes = sf2::protocol::encode_sync_request(request, 8, 123456u);
  ASSERT_FALSE(bytes.empty());
  write_all(simulator.fd(), bytes);

  std::optional<sf2::protocol::SyncResponse> response;
  const auto deadline = std::chrono::steady_clock::now() + 750ms;
  while (!response && std::chrono::steady_clock::now() < deadline) {
    const auto frame = simulator.read_frame(100ms);
    if (frame && frame->message_type == GIMBAL_V3_MSG_SYNC_RESPONSE) {
      response = sf2::protocol::decode_sync_response(
        std::span<const std::uint8_t>(frame->bytes, frame->size));
    }
  }

  ASSERT_TRUE(response.has_value());
  EXPECT_EQ(response->sync_id, request.sync_id);
  EXPECT_EQ(response->t1_vision_us, request.t1_vision_us);
  EXPECT_LE(response->t2_ec_receive_us, response->t3_ec_send_us);
}

TEST(V3EndToEndPty, EmitsStateAtFiveTimesTelemetryCadence)
{
  SimulatorProcess simulator;
  std::size_t states = 0;
  std::size_t telemetry = 0;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (states < 100 && std::chrono::steady_clock::now() < deadline) {
    const auto frame = simulator.read_frame(100ms);
    ASSERT_TRUE(frame.has_value());
    if (frame->message_type == GIMBAL_V3_MSG_STATE) {
      ++states;
    } else if (frame->message_type == GIMBAL_V3_MSG_TELEMETRY) {
      ++telemetry;
    }
  }

  EXPECT_EQ(states, 100u);
  EXPECT_GE(telemetry, 19u);
  EXPECT_LE(telemetry, 20u);
}

}  // namespace
