#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include "v3_ec_simulator_support.hpp"

extern "C"
{
#include "V3AimControl.h"
#include "V3AimWorld.h"
#include "V3CommandMailbox.h"
#include "gimbal_v3_wire.h"
}

namespace
{

constexpr std::uint16_t kPoseEpoch = 1;
constexpr float kMicroUnits = 1.0e6F;
constexpr float kQ14Scale = 16384.0F;
constexpr int kMinimumRateHz = 50;
constexpr int kMaximumRateHz = 10000;
constexpr auto kTelemetryPeriod = std::chrono::milliseconds(50);

volatile sig_atomic_t stop_requested = 0;

void request_stop(int)
{
  stop_requested = 1;
}

struct Options
{
  std::string port;
  int rate_hz = 100;
  float yaw_tau_ms = 50.0F;
  float pitch_tau_ms = 50.0F;
};

float parse_positive_float(const char * text, const char * option)
{
  char * end = nullptr;
  errno = 0;
  const float value = std::strtof(text, &end);
  if (errno != 0 || end == text || *end != '\0' || !std::isfinite(value) || value <= 0.0F) {
    throw std::invalid_argument(std::string(option) + " requires a positive number");
  }
  return value;
}

int parse_positive_int(const char * text, const char * option)
{
  char * end = nullptr;
  errno = 0;
  const long value = std::strtol(text, &end, 10);
  if (errno != 0 || end == text || *end != '\0' || value <= 0 ||
    value > std::numeric_limits<int>::max())
  {
    throw std::invalid_argument(std::string(option) + " requires a positive integer");
  }
  return static_cast<int>(value);
}

Options parse_options(int argc, char ** argv)
{
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (index + 1 >= argc) {
      throw std::invalid_argument("missing value for " + argument);
    }
    const char * value = argv[++index];
    if (argument == "--port") {
      options.port = value;
    } else if (argument == "--rate-hz") {
      options.rate_hz = parse_positive_int(value, "--rate-hz");
    } else if (argument == "--yaw-tau-ms") {
      options.yaw_tau_ms = parse_positive_float(value, "--yaw-tau-ms");
    } else if (argument == "--pitch-tau-ms") {
      options.pitch_tau_ms = parse_positive_float(value, "--pitch-tau-ms");
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  if (options.port.empty()) {
    throw std::invalid_argument("--port is required");
  }
  if (options.rate_hz < kMinimumRateHz || options.rate_hz > kMaximumRateHz) {
    throw std::invalid_argument(
            "--rate-hz must be in [50, 10000] Hz "
            "(controller dt 20 ms through 100 us)");
  }
  return options;
}

int open_serial_port(const std::string & path)
{
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    throw std::runtime_error("failed to open " + path + ": " + std::strerror(errno));
  }

  termios settings{};
  if (::tcgetattr(fd, &settings) != 0) {
    ::close(fd);
    throw std::runtime_error("tcgetattr failed");
  }
  ::cfmakeraw(&settings);
  ::cfsetispeed(&settings, B115200);
  ::cfsetospeed(&settings, B115200);
  settings.c_cflag |= CLOCAL | CREAD;
  if (::tcsetattr(fd, TCSANOW, &settings) != 0) {
    ::close(fd);
    throw std::runtime_error("tcsetattr failed");
  }
  return fd;
}

bool write_full(int fd, const std::uint8_t * bytes, std::size_t size)
{
  std::size_t offset = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while (offset < size && !stop_requested) {
    const auto count = ::write(fd, bytes + offset, size - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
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
      if (ready <= 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        return false;
      }
      continue;
    }
    return false;
  }
  return offset == size;
}

std::int32_t micro_units(float value)
{
  const double scaled = static_cast<double>(value) * kMicroUnits;
  const double clamped = std::clamp(
    scaled,
    static_cast<double>(std::numeric_limits<std::int32_t>::min()),
    static_cast<double>(std::numeric_limits<std::int32_t>::max()));
  return static_cast<std::int32_t>(std::lround(clamped));
}

std::int16_t q14(float value)
{
  const long scaled = std::lround(static_cast<double>(value) * kQ14Scale);
  return static_cast<std::int16_t>(std::clamp<long>(
    scaled,
    std::numeric_limits<std::int16_t>::min(),
    std::numeric_limits<std::int16_t>::max()));
}

std::uint16_t command_age_ms(
  std::uint32_t now_us, const v3_command_snapshot_t & command, bool available)
{
  if (!available) {
    return std::numeric_limits<std::uint16_t>::max();
  }
  const std::uint32_t age = (now_us - command.received_at_us) / 1000u;
  return static_cast<std::uint16_t>(std::min<std::uint32_t>(
    age, std::numeric_limits<std::uint16_t>::max()));
}

struct Plant
{
  float yaw_rad = 0.0F;
  float pitch_down_rad = 0.0F;
  float yaw_rate_rad_s = 0.0F;
  float pitch_rate_rad_s = 0.0F;
};

v3_quaternion_t plant_quaternion(const Plant & plant)
{
  const float half_yaw = 0.5F * plant.yaw_rad;
  const float half_pitch = 0.5F * plant.pitch_down_rad;
  const float cy = std::cos(half_yaw);
  const float sy = std::sin(half_yaw);
  const float cp = std::cos(half_pitch);
  const float sp = std::sin(half_pitch);
  return {cy * cp, -sy * sp, cy * sp, sy * cp};
}

v3_vector3_t plant_gyro(const Plant & plant)
{
  return {
    -plant.yaw_rate_rad_s * std::sin(plant.pitch_down_rad),
    plant.pitch_rate_rad_s,
    plant.yaw_rate_rad_s * std::cos(plant.pitch_down_rad)};
}

class Simulator
{
public:
  Simulator(int fd, const Options & options)
  : fd_(fd),
    dt_s_(1.0F / static_cast<float>(options.rate_hz)),
    period_(std::chrono::nanoseconds(
      static_cast<std::int64_t>(std::llround(1000000000.0 / options.rate_hz)))),
    yaw_tau_s_(options.yaw_tau_ms / 1000.0F),
    pitch_tau_s_(options.pitch_tau_ms / 1000.0F),
    config_(v3_aim_control_default_config()),
    started_at_(std::chrono::steady_clock::now())
  {
    gimbal_v3_parser_init(&parser_);
    v3_command_mailbox_init(&mailbox_, kPoseEpoch);
    v3_aim_control_init(&controller_);
    const v3_quaternion_t identity{1.0F, 0.0F, 0.0F, 0.0F};
    if (!v3_aim_world_init(
        &aim_world_, identity, v3_aim_world_default_mounting(), kPoseEpoch))
    {
      throw std::runtime_error("failed to initialize V3AimWorld");
    }
  }

  int run()
  {
    auto next_tick = started_at_;
    auto next_telemetry = started_at_;
    while (!stop_requested) {
      auto now = std::chrono::steady_clock::now();
      now_us_ = ec_time_us(now);
      drain_input(now_us_);

      now = std::chrono::steady_clock::now();
      if (now >= next_tick && !stop_requested) {
        now_us_ = ec_time_us(now);
        tick(now_us_);
        now = std::chrono::steady_clock::now();
        advance_deadline(next_tick, period_, now);
      }

      if (latest_telemetry_ && now >= next_telemetry && !stop_requested) {
        now_us_ = ec_time_us(now);
        emit_telemetry(*latest_telemetry_, now_us_);
        now = std::chrono::steady_clock::now();
        advance_deadline(next_telemetry, kTelemetryPeriod, now);
      }

      const auto wake_at = std::min(next_tick, next_telemetry);
      const auto remaining = std::clamp(
        wake_at - now,
        std::chrono::steady_clock::duration::zero(),
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::milliseconds(10)));
      const auto remaining_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(remaining);
      timespec timeout{};
      timeout.tv_sec = remaining_ns.count() / 1000000000;
      timeout.tv_nsec = remaining_ns.count() % 1000000000;
      pollfd descriptor{fd_, POLLIN, 0};
      const int ready = ::ppoll(&descriptor, 1, &timeout, nullptr);
      if (ready < 0 && errno != EINTR) {
        return 1;
      }
    }
    return 0;
  }

private:
  template<typename Duration>
  static void advance_deadline(
    std::chrono::steady_clock::time_point & deadline,
    Duration period,
    std::chrono::steady_clock::time_point now)
  {
    deadline += period;
    if (deadline <= now) {
      const auto periods_to_skip = (now - deadline) / period + 1;
      deadline += period * periods_to_skip;
    }
  }

  std::uint32_t ec_time_us(std::chrono::steady_clock::time_point now) const
  {
    return static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(now - started_at_).count());
  }

  void drain_input(std::uint32_t received_at_us)
  {
    std::array<std::uint8_t, 256> bytes{};
    while (!stop_requested) {
      const auto count = ::read(fd_, bytes.data(), bytes.size());
      if (count > 0) {
        for (ssize_t index = 0; index < count; ++index) {
          gimbal_v3_frame_t frame{};
          if (gimbal_v3_parser_feed_byte(
              &parser_, bytes[static_cast<std::size_t>(index)], &frame))
          {
            process_frame(frame, received_at_us);
          }
        }
        continue;
      }
      if (count < 0 && errno == EINTR) {
        continue;
      }
      if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return;
      }
      if (count == 0) {
        return;
      }
      stop_requested = 1;
      return;
    }
  }

  void process_frame(
    const gimbal_v3_frame_t & frame, std::uint32_t received_at_us)
  {
    if (frame.message_type == GIMBAL_V3_MSG_REFERENCE) {
      process_reference(frame, received_at_us);
    } else if (frame.message_type == GIMBAL_V3_MSG_SYNC_REQUEST) {
      answer_sync(frame, received_at_us);
    }
  }

  void process_reference(
    const gimbal_v3_frame_t & frame, std::uint32_t received_at_us)
  {
    gimbal_v3_reference_t decoded{};
    if (!gimbal_v3_decode_reference(frame.bytes, frame.size, &decoded)) {
      return;
    }

    const bool accepted =
      v3_command_mailbox_publish(&mailbox_, &frame, received_at_us);
    if (accepted) {
      if (last_accepted_sequence_) {
        const std::uint16_t distance =
          static_cast<std::uint16_t>(frame.sequence - *last_accepted_sequence_);
        if (distance > 1u && distance < 0x8000u) {
          rx_drop_count_ = static_cast<std::uint16_t>(
            rx_drop_count_ + static_cast<std::uint16_t>(distance - 1u));
        }
      }
      last_accepted_sequence_ = frame.sequence;
      mismatch_epoch_.reset();
      return;
    }

    if (decoded.pose_epoch != kPoseEpoch) {
      mismatch_epoch_ = decoded.pose_epoch;
    }
  }

  void answer_sync(
    const gimbal_v3_frame_t & frame, std::uint32_t received_at_us)
  {
    gimbal_v3_sync_request_t request{};
    if (!gimbal_v3_decode_sync_request(frame.bytes, frame.size, &request)) {
      return;
    }
    gimbal_v3_sync_response_t response{};
    response.sync_id = request.sync_id;
    response.t1_vision_us = request.t1_vision_us;
    response.t2_ec_receive_us = received_at_us;
    response.t3_ec_send_us = sf2::tools::v3_ec_sync_send_time(
      response.t2_ec_receive_us,
      ec_time_us(std::chrono::steady_clock::now()));
    std::array<std::uint8_t, GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE> bytes{};
    const auto size = gimbal_v3_encode_sync_response(
      bytes.data(), bytes.size(), sync_sequence_++, response.t3_ec_send_us, &response);
    if (size == 0u || !write_full(fd_, bytes.data(), size)) {
      throw std::runtime_error("failed to transmit V3 time-sync response");
    }
  }

  void tick(std::uint32_t tick_time_us)
  {
    if (!v3_aim_world_update(
        &aim_world_, plant_quaternion(plant_), plant_gyro(plant_), tick_time_us))
    {
      throw std::runtime_error("V3AimWorld rejected simulator plant state");
    }
    const auto attitude = v3_aim_world_snapshot(&aim_world_);

    v3_command_snapshot_t command{};
    const bool command_available = v3_command_mailbox_snapshot(&mailbox_, &command);
    auto reference = v3_reference_input_from_mailbox(&command, command_available);
    if (mismatch_epoch_) {
      if (!command_available) {
        reference.available = true;
        reference.control_enable = true;
        reference.received_at_us = 0u;
      }
      reference.pose_epoch = *mismatch_epoch_;
    }

    v3_aim_control_limits_t limits{};
    limits.safety_fire_permitted = true;
    limits.pitch_motor_rad = plant_.pitch_down_rad;
    limits.rx_crc_error_count = static_cast<std::uint16_t>(parser_.crc_errors);
    limits.rx_drop_count = rx_drop_count_;
    const auto output = v3_aim_control_step(
      &controller_, &reference, &attitude, &limits, tick_time_us, dt_s_, &config_);

    emit_state(attitude, command, command_available, output);
    latest_telemetry_ = output.telemetry;
    integrate_plant(output);
  }

  void emit_state(
    const v3_aim_world_snapshot_t & attitude,
    const v3_command_snapshot_t & command,
    bool command_available,
    const v3_aim_control_output_t & output)
  {
    gimbal_v3_state_t state{};
    state.pose_epoch = attitude.pose_epoch;
    state.control_mode = static_cast<std::uint8_t>(output.mode);
    state.status_flags = output.status_flags;
    if (rx_drop_count_ != 0u) {
      state.status_flags |= V3_STATUS_SEQUENCE_FAULT;
    }
    if (command_available) {
      state.last_command_sequence = command.sequence;
      state.echo_reference_time_ec_us = command.reference.reference_time_ec_us;
    }
    state.command_age_ms = command_age_ms(now_us_, command, command_available);
    state.qw_q14 = q14(attitude.q_aim_world_from_gimbal.w);
    state.qx_q14 = q14(attitude.q_aim_world_from_gimbal.x);
    state.qy_q14 = q14(attitude.q_aim_world_from_gimbal.y);
    state.qz_q14 = q14(attitude.q_aim_world_from_gimbal.z);
    state.yaw_actual_urad = micro_units(attitude.yaw_rad);
    state.pitch_actual_urad = micro_units(attitude.pitch_down_rad);
    state.yaw_rate_actual_urad_s = micro_units(attitude.yaw_rate_rad_s);
    state.pitch_rate_actual_urad_s = micro_units(attitude.pitch_rate_rad_s);

    std::array<std::uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> bytes{};
    const auto size = gimbal_v3_encode_state(
      bytes.data(), bytes.size(), state_sequence_++, attitude.sample_time_us, &state);
    if (size == 0u || !write_full(fd_, bytes.data(), size)) {
      throw std::runtime_error("failed to transmit V3 gimbal state");
    }
  }

  void emit_telemetry(
    const gimbal_v3_telemetry_t & telemetry, std::uint32_t sender_time_us)
  {
    std::array<std::uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE> bytes{};
    const auto size = gimbal_v3_encode_telemetry(
      bytes.data(), bytes.size(), telemetry_sequence_++, sender_time_us, &telemetry);
    if (size == 0u || !write_full(fd_, bytes.data(), size)) {
      throw std::runtime_error("failed to transmit V3 control telemetry");
    }
  }

  void integrate_plant(const v3_aim_control_output_t & output)
  {
    const float yaw_target_rate =
      output.yaw_current_request_normalized * config_.yaw.rate_limit_rad_s;
    const float pitch_target_rate =
      output.pitch_torque_request_normalized * config_.pitch.rate_limit_rad_s;
    const float yaw_alpha = 1.0F - std::exp(-dt_s_ / yaw_tau_s_);
    const float pitch_alpha = 1.0F - std::exp(-dt_s_ / pitch_tau_s_);
    plant_.yaw_rate_rad_s += yaw_alpha * (yaw_target_rate - plant_.yaw_rate_rad_s);
    plant_.pitch_rate_rad_s +=
      pitch_alpha * (pitch_target_rate - plant_.pitch_rate_rad_s);
    plant_.yaw_rad += plant_.yaw_rate_rad_s * dt_s_;
    plant_.pitch_down_rad += plant_.pitch_rate_rad_s * dt_s_;
  }

  int fd_;
  float dt_s_;
  std::chrono::nanoseconds period_;
  float yaw_tau_s_;
  float pitch_tau_s_;
  std::uint32_t now_us_ = 0;
  std::uint16_t state_sequence_ = 0;
  std::uint16_t telemetry_sequence_ = 0;
  std::uint16_t sync_sequence_ = 0;
  std::uint16_t rx_drop_count_ = 0;
  std::optional<std::uint16_t> last_accepted_sequence_;
  std::optional<std::uint16_t> mismatch_epoch_;
  std::optional<gimbal_v3_telemetry_t> latest_telemetry_;
  Plant plant_;
  gimbal_v3_parser_t parser_{};
  v3_command_mailbox_t mailbox_{};
  v3_aim_world_t aim_world_{};
  v3_aim_control_t controller_{};
  v3_aim_control_config_t config_{};
  std::chrono::steady_clock::time_point started_at_;
};

}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto options = parse_options(argc, argv);
    struct sigaction action{};
    action.sa_handler = request_stop;
    ::sigemptyset(&action.sa_mask);
    if (::sigaction(SIGINT, &action, nullptr) != 0 ||
      ::sigaction(SIGTERM, &action, nullptr) != 0)
    {
      throw std::runtime_error("failed to install signal handlers");
    }

    const int fd = open_serial_port(options.port);
    Simulator simulator(fd, options);
    const int result = simulator.run();
    ::close(fd);
    return result;
  } catch (const std::exception & error) {
    std::cerr << "v3_ec_simulator: " << error.what() << '\n';
    return 2;
  }
}
