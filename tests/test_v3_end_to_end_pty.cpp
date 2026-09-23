#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <sys/syscall.h>
#include <sys/timerfd.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <algorithm>
#include <climits>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "V3AimControl.h"
#include "gimbal_v3_wire.h"
#include "protocol/gimbal_v3.hpp"
#include "tools/v3_ec_simulator_support.hpp"

#ifndef V3_EC_SIMULATOR_PATH
#error "V3_EC_SIMULATOR_PATH must name the simulator executable"
#endif

namespace
{

using namespace std::chrono_literals;

constexpr double kPi = 3.14159265358979323846;

int poll_until_deadline(
  pollfd & descriptor,
  std::chrono::steady_clock::time_point deadline,
  const std::function<std::chrono::steady_clock::time_point()> & now,
  const std::function<int(pollfd *, nfds_t, int)> & poll_once);

double degrees_to_radians(double degrees)
{
  return degrees * kPi / 180.0;
}

bool write_all_bounded(
  int fd, std::span<const std::uint8_t> bytes,
  std::chrono::milliseconds timeout = 100ms)
{
  std::size_t offset = 0;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (offset < bytes.size()) {
    const auto written = ::write(fd, bytes.data() + offset, bytes.size() - offset);
    if (written > 0) {
      offset += static_cast<std::size_t>(written);
      continue;
    }
    if (written < 0 && errno == EINTR) {
      continue;
    }
    if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      pollfd descriptor{fd, POLLOUT, 0};
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now);
      const int ready = ::poll(
        &descriptor, 1, static_cast<int>(std::max<std::int64_t>(1, remaining.count())));
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      if (ready <= 0) {
        return false;
      }
      continue;
    }
    return false;
  }
  return true;
}

void write_all(int fd, std::span<const std::uint8_t> bytes)
{
  if (!write_all_bounded(fd, bytes)) {
    throw std::runtime_error("bounded PTY write failed");
  }
}

int poll_until_deadline(
  pollfd & descriptor,
  std::chrono::steady_clock::time_point deadline,
  const std::function<std::chrono::steady_clock::time_point()> & now,
  const std::function<int(pollfd *, nfds_t, int)> & poll_once)
{
  while (true) {
    const auto current = now();
    if (current >= deadline) {
      return 0;
    }
    const auto remaining =
      std::chrono::ceil<std::chrono::milliseconds>(deadline - current);
    const auto timeout_ms = static_cast<int>(std::clamp<std::int64_t>(
      remaining.count(), 1, INT_MAX));
    const int result = poll_once(&descriptor, 1, timeout_ms);
    if (result < 0 && errno == EINTR) {
      continue;
    }
    return result;
  }
}

int poll_until_deadline(
  pollfd & descriptor, std::chrono::steady_clock::time_point deadline)
{
  return poll_until_deadline(
    descriptor, deadline,
    [] { return std::chrono::steady_clock::now(); },
    [](pollfd * value, nfds_t count, int timeout_ms) {
      return ::poll(value, count, timeout_ms);
    });
}

int open_pidfd(pid_t child)
{
#if defined(SYS_pidfd_open)
  return static_cast<int>(::syscall(SYS_pidfd_open, child, 0));
#elif defined(__NR_pidfd_open)
  return static_cast<int>(::syscall(__NR_pidfd_open, child, 0));
#else
  static_cast<void>(child);
  errno = ENOSYS;
  return -1;
#endif
}

bool reap_child_bounded(
  pid_t child, std::chrono::milliseconds timeout, int & status)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  const int pid_fd = open_pidfd(child);
  if (pid_fd >= 0) {
    pollfd descriptor{pid_fd, POLLIN, 0};
    const int ready = poll_until_deadline(descriptor, deadline);
    ::close(pid_fd);
    if (ready <= 0) {
      return false;
    }
  }

  while (true) {
    const auto result = ::waitpid(child, &status, WNOHANG);
    if (result == child) {
      return true;
    }
    if (result < 0 && errno != EINTR) {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return false;
    }
    const auto remaining =
      std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
    const int wait_ms = static_cast<int>(std::clamp<std::int64_t>(
      remaining.count(), 1, 10));
    int wait_result = 0;
    do {
      wait_result = ::poll(nullptr, 0, wait_ms);
    } while (wait_result < 0 && errno == EINTR &&
      std::chrono::steady_clock::now() < deadline);
  }
}

bool terminate_child_bounded(pid_t child, int & status)
{
  if (::kill(child, SIGTERM) != 0 && errno != ESRCH) {
    return false;
  }
  if (reap_child_bounded(child, 250ms, status)) {
    return true;
  }
  if (::kill(child, SIGKILL) != 0 && errno != ESRCH) {
    return false;
  }
  return reap_child_bounded(child, 250ms, status);
}

class ChildGuard
{
public:
  explicit ChildGuard(pid_t child) : child_(child) {}

  ~ChildGuard()
  {
    if (child_ > 0) {
      int status = 0;
      terminate_child_bounded(child_, status);
    }
  }

  ChildGuard(const ChildGuard &) = delete;
  ChildGuard & operator=(const ChildGuard &) = delete;

  void release() { child_ = -1; }

private:
  pid_t child_;
};

class FdGuard
{
public:
  explicit FdGuard(int fd = -1) : fd_(fd) {}
  ~FdGuard()
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  FdGuard(const FdGuard &) = delete;
  FdGuard & operator=(const FdGuard &) = delete;

  int get() const { return fd_; }
  void reset(int fd = -1)
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = fd;
  }

private:
  int fd_;
};

void wait_on_timer(std::chrono::milliseconds duration)
{
  const int timer = ::timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC);
  if (timer < 0) {
    throw std::runtime_error("timerfd_create failed");
  }
  itimerspec specification{};
  specification.it_value.tv_sec = duration.count() / 1000;
  specification.it_value.tv_nsec = (duration.count() % 1000) * 1000000;
  if (::timerfd_settime(timer, 0, &specification, nullptr) != 0) {
    ::close(timer);
    throw std::runtime_error("timerfd_settime failed");
  }
  pollfd descriptor{timer, POLLIN, 0};
  int ready = 0;
  do {
    ready = ::poll(&descriptor, 1, static_cast<int>(duration.count() + 100));
  } while (ready < 0 && errno == EINTR);
  std::uint64_t expirations = 0;
  const bool expired = ready > 0 &&
    ::read(timer, &expirations, sizeof(expirations)) == sizeof(expirations);
  ::close(timer);
  if (!expired) {
    throw std::runtime_error("timer wait failed");
  }
}

std::size_t open_fd_count()
{
  return static_cast<std::size_t>(std::distance(
    std::filesystem::directory_iterator("/proc/self/fd"),
    std::filesystem::directory_iterator{}));
}

class SimulatorProcess
{
public:
  struct StateFrame
  {
    gimbal_v3_frame_t frame{};
    sf2::protocol::GimbalState state;
  };

  explicit SimulatorProcess(
    int rate_hz = 100, const std::string & executable = V3_EC_SIMULATOR_PATH)
  {
    char slave_name[128]{};
    if (::openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    const int master_flags = ::fcntl(master_fd_, F_GETFL, 0);
    if (master_flags < 0 ||
      ::fcntl(master_fd_, F_SETFL, master_flags | O_NONBLOCK) != 0)
    {
      close_descriptors();
      throw std::runtime_error("failed to make PTY master nonblocking");
    }

    int exec_status[2]{-1, -1};
    if (::pipe2(exec_status, O_CLOEXEC | O_NONBLOCK) != 0) {
      close_descriptors();
      throw std::runtime_error("exec status pipe failed");
    }

    child_ = ::fork();
    if (child_ < 0) {
      ::close(exec_status[0]);
      ::close(exec_status[1]);
      close_descriptors();
      throw std::runtime_error("fork failed");
    }
    if (child_ == 0) {
      ::close(exec_status[0]);
      ::close(master_fd_);
      ::close(slave_fd_);
      const auto rate = std::to_string(rate_hz);
      ::execl(
        executable.c_str(), executable.c_str(),
        "--port", slave_name,
        "--rate-hz", rate.c_str(),
        "--yaw-tau-ms", "50",
        "--pitch-tau-ms", "50",
        static_cast<char *>(nullptr));
      const int exec_error = errno;
      static_cast<void>(::write(exec_status[1], &exec_error, sizeof(exec_error)));
      _exit(127);
    }
    ::close(exec_status[1]);
    ::close(slave_fd_);
    slave_fd_ = -1;

    pollfd descriptor{exec_status[0], POLLIN | POLLHUP, 0};
    const auto exec_deadline = std::chrono::steady_clock::now() + 1000ms;
    const int ready = poll_until_deadline(descriptor, exec_deadline);
    int exec_error = 0;
    const auto count = ready > 0 ?
      ::read(exec_status[0], &exec_error, sizeof(exec_error)) : -1;
    ::close(exec_status[0]);
    if (ready <= 0 || count != 0) {
      int status = 0;
      terminate_child_bounded(child_, status);
      child_ = -1;
      close_descriptors();
      if (count > 0) {
        throw std::runtime_error(
                "simulator exec failed: " + std::string(std::strerror(exec_error)));
      }
      if (count < 0) {
        throw std::runtime_error("simulator exec handshake read failed");
      }
      throw std::runtime_error("simulator exec handshake timed out");
    }
    gimbal_v3_parser_init(&parser_);
  }

  ~SimulatorProcess()
  {
    if (child_ > 0) {
      int status = 0;
      terminate_child_bounded(child_, status);
      child_ = -1;
    }
    close_descriptors();
  }

  SimulatorProcess(const SimulatorProcess &) = delete;
  SimulatorProcess & operator=(const SimulatorProcess &) = delete;

  int fd() const { return master_fd_; }
  pid_t pid() const { return child_; }

  bool signal(int signal_number) const
  {
    return child_ > 0 && ::kill(child_, signal_number) == 0;
  }

  std::optional<int> wait_for_exit(std::chrono::milliseconds timeout)
  {
    int status = 0;
    if (child_ <= 0 || !reap_child_bounded(child_, timeout, status)) {
      return std::nullopt;
    }
    child_ = -1;
    return status;
  }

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
    return read_state_frame().state;
  }

  StateFrame read_state_frame()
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
        return {*frame, *state};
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
  void close_descriptors()
  {
    if (master_fd_ >= 0) {
      ::close(master_fd_);
      master_fd_ = -1;
    }
    if (slave_fd_ >= 0) {
      ::close(slave_fd_);
      slave_fd_ = -1;
    }
  }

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
  auto observed = simulator.read_state_frame();
  auto state = observed.state;
  ASSERT_EQ(state.pose_epoch, 1u);

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;
  reference.time_sync_valid = true;
  reference.reference_time_ec_us = observed.frame.sender_time_us;
  reference.yaw_rad = degrees_to_radians(5.0);

  std::uint16_t next_sequence = 1;
  for (std::size_t step = 0; step < 100; ++step) {
    reference.reference_time_ec_us = observed.frame.sender_time_us;
    const auto bytes = reference_bytes(reference, next_sequence++);
    ASSERT_FALSE(bytes.empty());
    write_all(simulator.fd(), bytes);
    do {
      observed = simulator.read_state_frame();
    } while (observed.state.last_command_sequence !=
      static_cast<std::uint16_t>(next_sequence - 1u));
    state = observed.state;
  }
  const auto sent_sequence = static_cast<std::uint16_t>(next_sequence - 1u);

  EXPECT_EQ(state.last_command_sequence, sent_sequence);
  EXPECT_NEAR(state.yaw_rad, degrees_to_radians(5.0), degrees_to_radians(0.5));
  EXPECT_NEAR(state.pitch_down_rad, 0.0, degrees_to_radians(0.1));
  EXPECT_FALSE(state.status_flags & V3_STATUS_WATCHDOG_HOLD);

  reference.yaw_rad = state.yaw_rad;
  reference.reference_time_ec_us = observed.frame.sender_time_us;
  state = send_and_wait_for_ack(simulator, reference, next_sequence++);
  ASSERT_TRUE(state.status_flags & V3_STATUS_FIRE_OUTPUT);

  while (state.command_age_ms <= 50u) {
    EXPECT_FALSE(state.status_flags & V3_STATUS_WATCHDOG_HOLD)
      << "watchdog asserted at " << state.command_age_ms << " ms";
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

TEST(V3EndToEndPty, RepeatedCrossEpochTrafficCannotRefreshAcceptedCommandAge)
{
  SimulatorProcess simulator;
  simulator.read_state();

  sf2::protocol::GimbalReference accepted;
  accepted.pose_epoch = 1;
  accepted.control_enable = true;
  accepted.target_valid = true;
  accepted.yaw_rad = degrees_to_radians(4.0);
  auto state = send_and_wait_for_ack(simulator, accepted, 40);
  const auto accepted_age = state.command_age_ms;

  auto rejected = accepted;
  rejected.pose_epoch = 2;
  for (std::uint16_t sequence = 41; sequence < 61; ++sequence) {
    write_all(simulator.fd(), reference_bytes(rejected, sequence));
    state = simulator.read_state();
    EXPECT_EQ(state.last_command_sequence, 40u);
  }

  EXPECT_GT(state.command_age_ms, 150u);
  EXPECT_GT(state.command_age_ms, accepted_age);
  EXPECT_TRUE(state.status_flags & V3_STATUS_POSE_EPOCH_MISMATCH);
  EXPECT_TRUE(state.status_flags & V3_STATUS_WATCHDOG_HOLD);
  EXPECT_FALSE(state.status_flags & V3_STATUS_TARGET_ACTIVE);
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
  std::uint16_t sequence = 1;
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
  std::uint16_t sequence = 1;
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
  std::uint16_t sequence = 1;
  auto state = run_tracking_steps(simulator, reference, sequence, 120);
  ASSERT_NEAR(state.yaw_rad, reference.yaw_rad, degrees_to_radians(0.75));

  state = run_tracking_steps(simulator, reference, sequence, 50);
  EXPECT_NEAR(state.yaw_rad, reference.yaw_rad, degrees_to_radians(0.5));
  EXPECT_GT(state.yaw_rad, degrees_to_radians(10.0));
}

TEST(V3EndToEndPty, AnswersTimeSyncWithEcReceiveAndSendTimes)
{
  SimulatorProcess simulator;
  const auto before = simulator.read_state_frame();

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
  EXPECT_GT(response->t2_ec_receive_us, before.frame.sender_time_us);
  EXPECT_GE(
    sf2::tools::v3_ec_modular_time_delta(
      response->t3_ec_send_us, response->t2_ec_receive_us),
    0);
}

TEST(V3EndToEndPty, SyncResponsePreservesValidSendTimeAcrossUint32Wrap)
{
  constexpr std::uint32_t receive_time = UINT32_MAX - 5u;
  constexpr std::uint32_t sampled_send_time = 3u;
  const auto send_time =
    sf2::tools::v3_ec_sync_send_time(receive_time, sampled_send_time);

  gimbal_v3_sync_response_t response{};
  response.sync_id = 91;
  response.t1_vision_us = UINT32_MAX - 100u;
  response.t2_ec_receive_us = receive_time;
  response.t3_ec_send_us = send_time;
  std::array<std::uint8_t, GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE> bytes{};
  const auto size = gimbal_v3_encode_sync_response(
    bytes.data(), bytes.size(), 7, send_time, &response);
  ASSERT_EQ(size, bytes.size());

  gimbal_v3_sync_response_t decoded{};
  ASSERT_TRUE(gimbal_v3_decode_sync_response(bytes.data(), bytes.size(), &decoded));
  EXPECT_EQ(decoded.t2_ec_receive_us, receive_time);
  EXPECT_EQ(decoded.t3_ec_send_us, sampled_send_time);
  EXPECT_GT(
    static_cast<std::int32_t>(
      decoded.t3_ec_send_us - decoded.t2_ec_receive_us),
    0);
}

TEST(V3EndToEndPty, EmitsRealTimestampedHundredAndTwentyHertzCadences)
{
  SimulatorProcess simulator;
  std::vector<std::uint32_t> state_times;
  std::vector<std::uint32_t> telemetry_times;
  std::vector<std::chrono::steady_clock::time_point> state_received_at;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (state_times.size() < 50 && std::chrono::steady_clock::now() < deadline) {
    const auto frame = simulator.read_frame(100ms);
    ASSERT_TRUE(frame.has_value());
    if (frame->message_type == GIMBAL_V3_MSG_STATE) {
      state_times.push_back(frame->sender_time_us);
      state_received_at.push_back(std::chrono::steady_clock::now());
    } else if (frame->message_type == GIMBAL_V3_MSG_TELEMETRY) {
      telemetry_times.push_back(frame->sender_time_us);
    }
  }

  ASSERT_EQ(state_times.size(), 50u);
  ASSERT_GE(telemetry_times.size(), 9u);
  ASSERT_LE(telemetry_times.size(), 10u);
  for (std::size_t index = 1; index < state_times.size(); ++index) {
    EXPECT_GE(state_times[index] - state_times[index - 1], 5000u);
    EXPECT_LE(state_times[index] - state_times[index - 1], 20000u);
  }
  for (std::size_t index = 1; index < telemetry_times.size(); ++index) {
    EXPECT_GE(telemetry_times[index] - telemetry_times[index - 1], 40000u);
    EXPECT_LE(telemetry_times[index] - telemetry_times[index - 1], 60000u);
  }
  const auto ec_span = state_times.back() - state_times.front();
  const auto wall_span = std::chrono::duration_cast<std::chrono::microseconds>(
    state_received_at.back() - state_received_at.front()).count();
  EXPECT_GE(ec_span, 450000u);
  EXPECT_LE(ec_span, 550000u);
  EXPECT_GE(wall_span, 450000);
  EXPECT_LE(wall_span, 650000);
}

TEST(V3EndToEndPty, TelemetryMaintainsTwentyHertzAtAcceptedControlRates)
{
  for (const int rate_hz : {50, 75}) {
    SimulatorProcess simulator(rate_hz);
    std::vector<std::uint32_t> telemetry_times;
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (telemetry_times.size() < 21 && std::chrono::steady_clock::now() < deadline) {
      const auto frame = simulator.read_frame(100ms);
      ASSERT_TRUE(frame.has_value()) << "rate " << rate_hz;
      if (frame->message_type == GIMBAL_V3_MSG_TELEMETRY) {
        telemetry_times.push_back(frame->sender_time_us);
      }
    }

    ASSERT_EQ(telemetry_times.size(), 21u) << "rate " << rate_hz;
    for (std::size_t index = 1; index < telemetry_times.size(); ++index) {
      const auto interval = telemetry_times[index] - telemetry_times[index - 1];
      EXPECT_GE(interval, 35000u) << "rate " << rate_hz;
      EXPECT_LE(interval, 65000u) << "rate " << rate_hz;
    }
    const auto span = telemetry_times.back() - telemetry_times.front();
    EXPECT_GE(span, 950000u) << "rate " << rate_hz;
    EXPECT_LE(span, 1050000u) << "rate " << rate_hz;
  }
}

TEST(V3EndToEndPty, FreshCommandAfterSchedulerDelayDoesNotInstantlyBecomeStale)
{
  SimulatorProcess simulator;
  const auto before = simulator.read_state_frame();
  ASSERT_TRUE(simulator.signal(SIGSTOP));

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 1;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.yaw_rad = degrees_to_radians(3.0);
  write_all(simulator.fd(), reference_bytes(reference, 300));
  wait_on_timer(120ms);
  ASSERT_TRUE(simulator.signal(SIGCONT));

  bool crossed_delayed_time = false;
  const auto deadline = std::chrono::steady_clock::now() + 750ms;
  while (!crossed_delayed_time && std::chrono::steady_clock::now() < deadline) {
    const auto observed = simulator.read_state_frame();
    if (observed.state.last_command_sequence != 300u) {
      continue;
    }
    EXPECT_LE(observed.state.command_age_ms, 20u);
    EXPECT_FALSE(observed.state.status_flags & V3_STATUS_WATCHDOG_HOLD);
    crossed_delayed_time =
      observed.frame.sender_time_us - before.frame.sender_time_us >= 100000u;
  }
  EXPECT_TRUE(crossed_delayed_time);
}

TEST(V3EndToEndPty, ParentWriteDeadlineHandlesBackpressure)
{
  int descriptors[2]{-1, -1};
  ASSERT_EQ(::pipe2(descriptors, O_CLOEXEC | O_NONBLOCK), 0);
  FdGuard read_end(descriptors[0]);
  FdGuard write_end(descriptors[1]);
  std::uint8_t byte = 0;
  while (true) {
    const auto count = ::write(write_end.get(), &byte, 1);
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      break;
    }
    ASSERT_EQ(count, 1);
  }
  const auto started = std::chrono::steady_clock::now();
  EXPECT_FALSE(write_all_bounded(write_end.get(), std::span(&byte, 1), 20ms));
  EXPECT_LT(std::chrono::steady_clock::now() - started, 100ms);
}

TEST(V3EndToEndPty, ChildTerminatesInsteadOfSilentlyDroppingBackpressuredOutput)
{
  SimulatorProcess simulator;
  const auto status = simulator.wait_for_exit(3500ms);
  ASSERT_TRUE(status.has_value());
  EXPECT_TRUE(WIFEXITED(*status));
  EXPECT_EQ(WEXITSTATUS(*status), 2);
}

TEST(V3EndToEndPty, RejectsRatesOutsideControllerDtContract)
{
  for (const int rate : {20, 10020}) {
    SimulatorProcess simulator(rate);
    const auto status = simulator.wait_for_exit(750ms);
    ASSERT_TRUE(status.has_value()) << "rate " << rate << " did not fail";
    EXPECT_TRUE(WIFEXITED(*status));
    EXPECT_EQ(WEXITSTATUS(*status), 2);
  }

  SimulatorProcess minimum_valid_rate(50);
  const auto state = minimum_valid_rate.read_state();
  EXPECT_FALSE(state.status_flags & V3_STATUS_LOOP_TIMING_FAULT);
}

TEST(V3EndToEndPty, ExecFailureIsImmediateSpecificAndLeakFree)
{
  const auto before = open_fd_count();
  const auto started = std::chrono::steady_clock::now();
  try {
    SimulatorProcess simulator(100, "/definitely/missing/v3_ec_simulator");
    FAIL() << "missing simulator executable unexpectedly started";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("simulator exec failed"), std::string::npos);
  }
  EXPECT_LT(std::chrono::steady_clock::now() - started, 500ms);
  EXPECT_EQ(open_fd_count(), before);
}

TEST(V3EndToEndPty, ExecPollInterruptsConsumeOneAbsoluteDeadline)
{
  using Clock = std::chrono::steady_clock;
  const auto started = Clock::time_point{};
  std::array<Clock::time_point, 4> times{
    started, started + 400ms, started + 800ms, started + 1000ms};
  std::size_t now_index = 0;
  std::vector<int> timeouts;
  pollfd descriptor{-1, POLLIN, 0};

  const auto result = poll_until_deadline(
    descriptor, started + 1000ms,
    [&] {
      const auto index = std::min(now_index, times.size() - 1);
      ++now_index;
      return times[index];
    },
    [&](pollfd *, nfds_t, int timeout_ms) {
      timeouts.push_back(timeout_ms);
      errno = EINTR;
      return -1;
    });

  EXPECT_EQ(result, 0);
  EXPECT_EQ(timeouts, (std::vector<int>{1000, 600, 200}));
}

TEST(V3EndToEndPty, BoundedReaperKillsChildThatIgnoresSigterm)
{
  int ready_pipe[2]{-1, -1};
  ASSERT_EQ(::pipe2(ready_pipe, O_CLOEXEC), 0);
  FdGuard read_end(ready_pipe[0]);
  FdGuard write_end(ready_pipe[1]);
  const pid_t child = ::fork();
  if (child < 0) {
    ADD_FAILURE() << "fork failed";
    return;
  }
  if (child == 0) {
    ::close(read_end.get());
    ::signal(SIGTERM, SIG_IGN);
    const std::uint8_t ready = 1;
    static_cast<void>(::write(write_end.get(), &ready, 1));
    while (true) {
      ::pause();
    }
  }

  ChildGuard child_guard(child);
  write_end.reset();
  pollfd descriptor{read_end.get(), POLLIN, 0};
  const int ready_result = ::poll(&descriptor, 1, 500);
  EXPECT_EQ(ready_result, 1);
  if (ready_result != 1) {
    return;
  }
  std::uint8_t ready = 0;
  const auto read_result = ::read(read_end.get(), &ready, 1);
  EXPECT_EQ(read_result, 1);
  if (read_result != 1) {
    return;
  }

  int status = 0;
  const auto started = std::chrono::steady_clock::now();
  const bool terminated = terminate_child_bounded(child, status);
  EXPECT_TRUE(terminated);
  if (!terminated) {
    return;
  }
  child_guard.release();
  EXPECT_LT(std::chrono::steady_clock::now() - started, 750ms);
  EXPECT_TRUE(WIFSIGNALED(status));
  EXPECT_EQ(WTERMSIG(status), SIGKILL);
}

}  // namespace
