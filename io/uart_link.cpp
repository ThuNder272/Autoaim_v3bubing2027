#include "io/uart_link.hpp"

#include <serial/serial.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <thread>
#include <vector>

#include "tools/math_tools.hpp"

namespace sf2
{
namespace io
{
namespace
{
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr auto kErrorLogInterval = std::chrono::seconds(1);

double normalize_deg(double angle_deg)
{
  while (angle_deg > 180.0) angle_deg -= 360.0;
  while (angle_deg <= -180.0) angle_deg += 360.0;
  return angle_deg;
}

double lerp_angle_deg(double a_deg, double b_deg, double ratio)
{
  const auto delta_deg = normalize_deg(b_deg - a_deg);
  return normalize_deg(a_deg + delta_deg * ratio);
}

bool starts_with(const std::string & value, const std::string & prefix)
{
  return value.rfind(prefix, 0) == 0;
}

std::string normalize_port_value(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}

std::string auto_detect_serial_port()
{
  namespace fs = std::filesystem;
  std::vector<std::string> candidates;
  std::error_code error;
  for (const auto & entry : fs::directory_iterator("/dev", error)) {
    if (error) {
      break;
    }
    const auto name = entry.path().filename().string();
    if (
      starts_with(name, "ttyUSB") || starts_with(name, "ttyACM") || starts_with(name, "ttyTHS") ||
      starts_with(name, "ttyAMA"))
    {
      candidates.push_back(entry.path().string());
    }
  }
  std::sort(candidates.begin(), candidates.end());
  return candidates.empty() ? std::string {} : candidates.front();
}

std::pair<double, double> quaternion_to_yaw_pitch_deg(const Eigen::Quaterniond & quaternion)
{
  const auto ypr = tools::eulers(quaternion.normalized(), 2, 1, 0);
  return {ypr[0] * kRadToDeg, ypr[1] * kRadToDeg};
}
}  // namespace

UartLink::UartLink(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  port_ = yaml["serial"]["port"] ? yaml["serial"]["port"].as<std::string>() : "";
  auto_port_ = normalize_port_value(port_) == "auto" || port_.empty();
  if (auto_port_) {
    port_.clear();
  }
  baud_ = yaml["serial"]["baud"].as<int>();
  const auto send_rate_hz = yaml["serial"]["send_rate_hz"].as<double>();
  send_interval_s_ = send_rate_hz > 1e-6 ? 1.0 / send_rate_hz : 0.0;
  angle_scale_ = yaml["serial"]["angle_scale"] ? yaml["serial"]["angle_scale"].as<double>() : 100.0;
  simulate_feedback_ =
    yaml["serial"]["simulate_feedback"] ? yaml["serial"]["simulate_feedback"].as<bool>() : false;
  tx_invert_yaw_ = yaml["serial"]["tx_invert_yaw"].as<bool>();
  tx_invert_pitch_ = yaml["serial"]["tx_invert_pitch"].as<bool>();
  rx_invert_yaw_ = yaml["serial"]["rx_invert_yaw"].as<bool>();
  rx_invert_pitch_ = yaml["serial"]["rx_invert_pitch"].as<bool>();
  pose_invert_pitch_ = yaml["serial"]["pose_invert_pitch"]
                         ? yaml["serial"]["pose_invert_pitch"].as<bool>()
                         : false;
  feedback_timeout_ms_ = yaml["serial"]["feedback_timeout_ms"].as<int>();
  pose_history_s_ =
    yaml["serial"]["pose_history_ms"] ? yaml["serial"]["pose_history_ms"].as<double>() / 1e3 : 1.0;
  pose_timeout_ms_ =
    yaml["serial"]["pose_timeout_ms"] ? yaml["serial"]["pose_timeout_ms"].as<int>() : feedback_timeout_ms_;
  pose_max_lookup_gap_ms_ =
    yaml["serial"]["pose_max_lookup_gap_ms"] ? yaml["serial"]["pose_max_lookup_gap_ms"].as<double>() : 12.0;
  pose_transport_delay_ms_ =
    yaml["serial"]["pose_transport_delay_ms"] ? yaml["serial"]["pose_transport_delay_ms"].as<double>() : 5.0;
  pose_prefer_quaternion_ =
    yaml["serial"]["pose_prefer_quaternion"] ? yaml["serial"]["pose_prefer_quaternion"].as<bool>() : true;
  fixed_bullet_speed_ = yaml["serial"]["fixed_bullet_speed"].as<double>();
  // Compensated samples are stamped earlier by transport delay. Admit them using an
  // effective gap so the delay only shifts interpolation, not live lookup rejection.
  if (pose_transport_delay_ms_ < 0.0) {
    pose_transport_delay_ms_ = 0.0;
  }
  if (pose_transport_delay_ms_ > 0.0 &&
      pose_transport_delay_ms_ >= pose_max_lookup_gap_ms_) {
    std::cerr << "[uart] warning: pose_transport_delay_ms (" << pose_transport_delay_ms_
              << ") >= pose_max_lookup_gap_ms (" << pose_max_lookup_gap_ms_
              << "); widening effective lookup gap by the delay so pose_at() stays usable"
              << std::endl;
  }
  init_serial_dump(config_path, yaml);

  if (simulate_feedback_) {
    feedback_.valid = true;
    feedback_.timestamp = std::chrono::steady_clock::now();
    std::cout << "[uart] simulated feedback enabled" << std::endl;
  } else {
    try_open();
    read_thread_ = std::thread(&UartLink::read_loop, this);
  }
}

UartLink::~UartLink()
{
  stop_ = true;
  if (read_thread_.joinable()) {
    read_thread_.join();
  }
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (serial_ && serial_->isOpen()) {
    serial_->close();
  }
  std::lock_guard<std::mutex> dump_lock(dump_mutex_);
  flush_serial_dump_locked();
}

bool UartLink::is_open() const
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  return serial_ && serial_->isOpen();
}

bool UartLink::feedback_fresh() const
{
  return legacy_feedback_fresh();
}

bool UartLink::legacy_feedback_fresh() const
{
  if (simulate_feedback_) {
    return true;
  }
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if (!feedback_.valid) {
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto age_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(now - feedback_.timestamp).count();
  return age_ms <= feedback_timeout_ms_;
}

bool UartLink::latency_echo_fresh() const
{
  std::lock_guard<std::mutex> lock(latency_mutex_);
  if (!latency_echo_valid_) {
    return false;
  }
  const auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - latency_echo_received_at_).count();
  return age_ms <= feedback_timeout_ms_;
}

bool UartLink::pose_feedback_fresh() const
{
  if (simulate_feedback_) {
    return false;
  }

  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(pose_mutex_);
  auto latest_age_ms = [&](const std::deque<PoseSample> & history) {
    if (history.empty()) {
      return std::numeric_limits<double>::infinity();
    }
    return std::chrono::duration<double, std::milli>(now - history.back().timestamp).count();
  };

  const auto imu_age_ms = latest_age_ms(imu_pose_history_);
  const auto legacy_age_ms = latest_age_ms(legacy_pose_history_);
  if (pose_prefer_quaternion_) {
    return imu_age_ms <= pose_timeout_ms_ || legacy_age_ms <= pose_timeout_ms_;
  }
  return legacy_age_ms <= pose_timeout_ms_ || imu_age_ms <= pose_timeout_ms_;
}

Feedback UartLink::latest_feedback() const
{
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  return feedback_;
}

std::optional<protocol::DebugTelemetryPacket> UartLink::latest_debug_telemetry() const
{
  std::lock_guard<std::mutex> lock(debug_mutex_);
  return latest_debug_;
}

bool UartLink::debug_telemetry_fresh() const
{
  std::lock_guard<std::mutex> lock(debug_mutex_);
  if (!latest_debug_.has_value() ||
      debug_received_at_ == std::chrono::steady_clock::time_point::min()) {
    return false;
  }
  const auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - debug_received_at_)
                        .count();
  return age_ms <= 500;
}

UartStats UartLink::stats() const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  return stats_;
}

std::optional<PoseLookup> UartLink::pose_at(std::chrono::steady_clock::time_point query_time) const
{
  if (simulate_feedback_) {
    PoseLookup lookup;
    lookup.valid = true;
    lookup.has_quaternion = true;
    lookup.quaternion = Eigen::Quaterniond::Identity();
    lookup.yaw_deg = 0.0;
    lookup.pitch_deg = 0.0;
    lookup.source = "simulate";
    lookup.mode = "identity";
    lookup.query_age_ms = 0.0;
    lookup.feedback_age_ms = 0.0;
    return lookup;
  }

  std::lock_guard<std::mutex> lock(pose_mutex_);
  if (pose_prefer_quaternion_) {
    if (auto lookup = lookup_pose_locked(imu_pose_history_, query_time, "imu")) {
      return lookup;
    }
    return lookup_pose_locked(legacy_pose_history_, query_time, "legacy");
  }

  if (auto lookup = lookup_pose_locked(legacy_pose_history_, query_time, "legacy")) {
    return lookup;
  }
  return lookup_pose_locked(imu_pose_history_, query_time, "imu");
}

bool UartLink::simulate_feedback() const { return simulate_feedback_; }

double UartLink::latest_latency_ms() const
{
  std::lock_guard<std::mutex> lock(latency_mutex_);
  return latest_latency_ms_;
}

void UartLink::send(const protocol::AimPacketCommand & command)
{
  protocol::AimPacketCommand tx = command;
  if (tx_invert_yaw_) {
    tx.yaw_deg = -tx.yaw_deg;
  }
  if (tx_invert_pitch_) {
    tx.pitch_deg = -tx.pitch_deg;
  }
  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(tx_timing_mutex_);
    if (
      send_interval_s_ > 0.0 &&
      last_tx_time_ != std::chrono::steady_clock::time_point::min() &&
      std::chrono::duration<double>(now - last_tx_time_).count() < send_interval_s_)
    {
      return;
    }
    last_tx_time_ = now;
  }
  tx.has_target = command.has_target;
  tx.fire = command.has_target ? tx.fire : false;
  tx.tx_timestamp_ms = static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());

  if (simulate_feedback_) {
    const auto packet = protocol::build_armor_packet(tx, angle_scale_);
    record_tx_simulated();
    log_tx_packet(now, tx, packet, true);
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      feedback_.valid = true;
      feedback_.shoot = command.fire;
      feedback_.yaw_deg = command.yaw_deg;
      feedback_.pitch_deg = command.pitch_deg;
      feedback_.yaw_rate_dps = 0.0;
      feedback_.pitch_rate_dps = 0.0;
      feedback_.timestamp = now;
    }
    return;
  }

  const auto packet = protocol::build_armor_packet(tx, angle_scale_);
  std::size_t written = 0;
  bool port_closed = false;
  bool write_failed = false;
  std::string write_error;
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (!serial_ || !serial_->isOpen()) {
      port_closed = true;
    } else try {
      written = serial_->write(packet.data(), packet.size());
    } catch (const std::exception & e) {
      write_failed = true;
      write_error = e.what();
      try {
        serial_->close();
      } catch (const std::exception &) {
      }
      serial_.reset();
      request_parser_reset();
    }
  }

  if (port_closed) {
    record_tx_dropped_closed();
    return;
  }
  if (write_failed) {
    record_write_error(write_error);
    return;
  }
  if (written != packet.size()) {
    record_short_write(packet.size(), written);
    return;
  }
  record_tx_success(written);
  log_tx_packet(now, tx, packet, false);
}

double UartLink::bullet_speed() const { return fixed_bullet_speed_; }

void UartLink::try_open()
{
  const auto now = std::chrono::steady_clock::now();
  if (last_open_attempt_ != std::chrono::steady_clock::time_point::min()) {
    const auto dt = std::chrono::duration<double>(now - last_open_attempt_).count();
    if (dt < 1.0) {
      return;
    }
  }
  last_open_attempt_ = now;

  bool open_failed = false;
  std::string open_error;
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (serial_ && serial_->isOpen()) {
      return;
    }
    if (auto_port_) {
      const auto detected_port = auto_detect_serial_port();
      if (detected_port.empty()) {
        return;
      }
      if (detected_port != port_) {
        port_ = detected_port;
        std::cout << "[uart] auto-selected port " << port_ << std::endl;
      }
    }
    if (port_.empty()) {
      return;
    }
    try {
      serial_ = std::make_unique<serial::Serial>(
        port_, static_cast<uint32_t>(baud_), serial::Timeout::simpleTimeout(2));
      std::cout << "[uart] opened " << port_ << " @ " << baud_ << std::endl;
    } catch (const std::exception & e) {
      open_failed = true;
      open_error = e.what();
      serial_.reset();
      request_parser_reset();
    }
  }
  if (open_failed) {
    record_open_error(open_error);
  }
}

void UartLink::read_loop()
{
  while (!stop_) {
    apply_pending_parser_reset();
    if (!is_open()) {
      try_open();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    std::array<std::uint8_t, 64> chunk {};
    size_t read_size = 0;
    bool read_failed = false;
    std::uint64_t read_generation = 0;
    std::string read_error;
    std::string read_error_stage;
    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      if (!serial_ || !serial_->isOpen()) {
        continue;
      }
      read_generation = connection_generation_.load(std::memory_order_acquire);
      try {
        std::size_t available = 0;
        try {
          available = serial_->available();
        } catch (const std::exception & e) {
          read_failed = true;
          read_error = e.what();
          read_error_stage = "available";
          throw;
        }
        if (available > 0) {
          try {
            read_size = serial_->read(chunk.data(), std::min<size_t>(available, chunk.size()));
          } catch (const std::exception & e) {
            read_failed = true;
            read_error = e.what();
            read_error_stage = "read";
            throw;
          }
        }
      } catch (const std::exception &) {
        read_size = 0;
        try {
          serial_->close();
        } catch (const std::exception &) {
        }
        serial_.reset();
        request_parser_reset();
      }
    }

    if (read_failed) {
      apply_pending_parser_reset();
      record_read_error(read_error_stage, read_error);
      continue;
    }
    if (read_size == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    if (connection_generation_.load(std::memory_order_acquire) != read_generation) {
      apply_pending_parser_reset();
      continue;
    }

    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.rx_bytes += read_size;
    }
    parser_.append(std::span<const std::uint8_t>(chunk.data(), read_size));
    const auto frames = parser_.take_frames();
    update_parser_stats();
    for (const auto & frame : frames) {
      const auto received_at = std::chrono::steady_clock::now();
      if (const auto * legacy = std::get_if<protocol::LegacyFeedbackPacket>(&frame)) {
        process_legacy_frame(*legacy, received_at);
      } else if (const auto * latency = std::get_if<protocol::LatencyEchoPacket>(&frame)) {
        process_latency_frame(*latency, received_at);
      } else if (const auto * debug = std::get_if<protocol::DebugTelemetryPacket>(&frame)) {
        process_debug_frame(*debug, received_at);
      }
    }
  }
}

void UartLink::process_legacy_frame(
  const protocol::LegacyFeedbackPacket & packet,
  std::chrono::steady_clock::time_point received_at)
{
  double yaw_deg = rx_invert_yaw_ ? -packet.yaw_deg : packet.yaw_deg;
  double pitch_deg = rx_invert_pitch_ ? -packet.pitch_deg : packet.pitch_deg;
  double yaw_rate_dps = 0.0;
  double pitch_rate_dps = 0.0;
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    if (feedback_.valid && feedback_.timestamp != std::chrono::steady_clock::time_point::min()) {
      const auto dt = std::max(
        1e-3, std::chrono::duration<double>(received_at - feedback_.timestamp).count());
      yaw_rate_dps = normalize_deg(yaw_deg - feedback_.yaw_deg) / dt;
      pitch_rate_dps = normalize_deg(pitch_deg - feedback_.pitch_deg) / dt;
    }
    feedback_.valid = true;
    feedback_.mode = packet.mode;
    feedback_.shoot = packet.shoot != 0;
    feedback_.yaw_deg = yaw_deg;
    feedback_.pitch_deg = pitch_deg;
    feedback_.yaw_rate_dps = yaw_rate_dps;
    feedback_.pitch_rate_dps = pitch_rate_dps;
    feedback_.has_quaternion = false;
    feedback_.timestamp = received_at;
  }
  const auto pose_timestamp =
    received_at - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double, std::milli>(pose_transport_delay_ms_));
  const double pose_pitch_deg = pose_invert_pitch_ ? -pitch_deg : pitch_deg;
  push_legacy_pose_sample(
    {pose_timestamp, false, Eigen::Quaterniond::Identity(), yaw_deg, pose_pitch_deg});

  const std::array<std::uint8_t, 8> payload{
    0xAA, packet.mode,
    static_cast<std::uint8_t>(packet.yaw_raw & 0xFF),
    static_cast<std::uint8_t>((packet.yaw_raw >> 8) & 0xFF),
    static_cast<std::uint8_t>(packet.pitch_raw & 0xFF),
    static_cast<std::uint8_t>((packet.pitch_raw >> 8) & 0xFF),
    packet.shoot, 0xBB};
  log_rx_packet(
    received_at, "legacy", payload.data(), payload.size(), true, packet.mode, packet.shoot != 0,
    yaw_deg, pitch_deg, yaw_rate_dps, pitch_rate_dps, std::nullopt, false);
}

void UartLink::process_latency_frame(
  const protocol::LatencyEchoPacket & packet,
  std::chrono::steady_clock::time_point received_at)
{
  const auto now_ms = static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
  const auto elapsed_ms = static_cast<std::uint32_t>(now_ms - packet.echoed_timestamp_ms);

  bool duplicate = false;
  bool out_of_window = false;
  {
    std::lock_guard<std::mutex> lock(latency_mutex_);
    latency_echo_valid_ = true;
    latency_echo_received_at_ = received_at;
    duplicate =
      packet.echoed_timestamp_ms != 0u &&
      last_latency_echo_timestamp_ms_ != 0u &&
      packet.echoed_timestamp_ms == last_latency_echo_timestamp_ms_;
    out_of_window =
      packet.echoed_timestamp_ms != 0u && !duplicate &&
      (elapsed_ms == 0u || elapsed_ms >= 2000u);
    if (packet.echoed_timestamp_ms != 0u && !duplicate && !out_of_window) {
      latest_latency_ms_ = static_cast<double>(elapsed_ms) * 0.5;
    }
    if (packet.echoed_timestamp_ms != 0u) {
      last_latency_echo_timestamp_ms_ = packet.echoed_timestamp_ms;
    }
  }
  if (duplicate || out_of_window) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    if (duplicate) {
      ++stats_.duplicate_latency_echoes;
    } else {
      ++stats_.out_of_window_latency_echoes;
    }
  }

  bool has_quaternion = false;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  if (const auto quaternion = protocol::valid_optional_quaternion(packet)) {
    const auto normalized_quaternion = quaternion->normalized();
    has_quaternion = true;
    const auto angles = quaternion_to_yaw_pitch_deg(normalized_quaternion);
    yaw_deg = angles.first;
    pitch_deg = angles.second;
    const auto pose_timestamp =
      received_at - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                      std::chrono::duration<double, std::milli>(pose_transport_delay_ms_));
    push_imu_pose_sample({pose_timestamp, true, normalized_quaternion, yaw_deg, pitch_deg});
  }

  const auto raw16 = [](std::int16_t value) {
    return static_cast<std::uint16_t>(value);
  };
  const auto qx = raw16(packet.qx_raw);
  const auto qy = raw16(packet.qy_raw);
  const auto qz = raw16(packet.qz_raw);
  const auto qw = raw16(packet.qw_raw);
  const std::array<std::uint8_t, 16> payload{
    0xAC, 0x01,
    static_cast<std::uint8_t>(packet.echoed_timestamp_ms & 0xFF),
    static_cast<std::uint8_t>((packet.echoed_timestamp_ms >> 8) & 0xFF),
    static_cast<std::uint8_t>((packet.echoed_timestamp_ms >> 16) & 0xFF),
    static_cast<std::uint8_t>((packet.echoed_timestamp_ms >> 24) & 0xFF),
    static_cast<std::uint8_t>(qx & 0xFF), static_cast<std::uint8_t>((qx >> 8) & 0xFF),
    static_cast<std::uint8_t>(qy & 0xFF), static_cast<std::uint8_t>((qy >> 8) & 0xFF),
    static_cast<std::uint8_t>(qz & 0xFF), static_cast<std::uint8_t>((qz >> 8) & 0xFF),
    static_cast<std::uint8_t>(qw & 0xFF), static_cast<std::uint8_t>((qw >> 8) & 0xFF),
    packet.flags, 0xCA};
  log_rx_packet(
    received_at, "latency", payload.data(), payload.size(), true, 0, false, yaw_deg, pitch_deg,
    0.0, 0.0, packet.echoed_timestamp_ms, has_quaternion);
}

void UartLink::process_debug_frame(
  const protocol::DebugTelemetryPacket & packet,
  std::chrono::steady_clock::time_point received_at)
{
  {
    std::lock_guard<std::mutex> lock(debug_mutex_);
    latest_debug_ = packet;
    debug_received_at_ = received_at;
  }
}

void UartLink::update_parser_stats()
{
  const auto parser_stats = parser_.stats();
  const auto counter_delta = [](std::size_t current, std::size_t previous) {
    return current >= previous ? current - previous : 0;
  };
  std::lock_guard<std::mutex> lock(stats_mutex_);
  stats_.noise_bytes +=
    counter_delta(parser_stats.noise_bytes, parser_stats_snapshot_.noise_bytes);
  stats_.legacy_valid_frames +=
    counter_delta(parser_stats.legacy_valid_frames, parser_stats_snapshot_.legacy_valid_frames);
  stats_.legacy_invalid_frames +=
    counter_delta(parser_stats.legacy_invalid_frames, parser_stats_snapshot_.legacy_invalid_frames);
  stats_.latency_valid_frames +=
    counter_delta(parser_stats.latency_valid_frames, parser_stats_snapshot_.latency_valid_frames);
  stats_.latency_invalid_frames +=
    counter_delta(parser_stats.latency_invalid_frames, parser_stats_snapshot_.latency_invalid_frames);
  stats_.debug_valid_frames +=
    counter_delta(parser_stats.debug_valid_frames, parser_stats_snapshot_.debug_valid_frames);
  stats_.debug_invalid_frames +=
    counter_delta(parser_stats.debug_invalid_frames, parser_stats_snapshot_.debug_invalid_frames);
  stats_.buffered_bytes = parser_stats.buffered_bytes;
  parser_stats_snapshot_ = parser_stats;
}

void UartLink::request_parser_reset()
{
  connection_generation_.fetch_add(1, std::memory_order_release);
}

void UartLink::apply_pending_parser_reset()
{
  const auto requested_generation = connection_generation_.load(std::memory_order_acquire);
  if (requested_generation == parser_generation_) {
    return;
  }
  parser_ = protocol::EcUartStreamParser{};
  parser_stats_snapshot_ = protocol::ParserStats{};
  parser_generation_ = requested_generation;
  std::lock_guard<std::mutex> lock(stats_mutex_);
  stats_.buffered_bytes = 0;
}

void UartLink::record_read_error(const std::string & stage, const std::string & message)
{
  const auto now = std::chrono::steady_clock::now();
  bool should_log = false;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.read_errors;
    if (stage == "available") {
      ++stats_.available_errors;
    } else {
      ++stats_.data_read_errors;
    }
    stats_.last_read_error = message;
    stats_.last_error_kind = "read";
    stats_.last_error_message = message;
    should_log =
      last_read_error_log_ == std::chrono::steady_clock::time_point::min() ||
      now - last_read_error_log_ >= kErrorLogInterval;
    if (should_log) {
      last_read_error_log_ = now;
    }
  }
  if (should_log) {
    std::cerr << "[uart] " << stage << " failed: " << message << std::endl;
  }
}

void UartLink::record_write_error(const std::string & message)
{
  const auto now = std::chrono::steady_clock::now();
  bool should_log = false;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.write_errors;
    stats_.last_write_error = message;
    stats_.last_error_kind = "write";
    stats_.last_error_message = message;
    should_log =
      last_write_error_log_ == std::chrono::steady_clock::time_point::min() ||
      now - last_write_error_log_ >= kErrorLogInterval;
    if (should_log) {
      last_write_error_log_ = now;
    }
  }
  if (should_log) {
    std::cerr << "[uart] send failed: " << message << std::endl;
  }
}

void UartLink::record_open_error(const std::string & message)
{
  const auto now = std::chrono::steady_clock::now();
  bool should_log = false;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.open_errors;
    stats_.last_open_error = message;
    stats_.last_error_kind = "open";
    stats_.last_error_message = message;
    should_log =
      last_open_error_log_ == std::chrono::steady_clock::time_point::min() ||
      now - last_open_error_log_ >= kErrorLogInterval;
    if (should_log) {
      last_open_error_log_ = now;
    }
  }
  if (should_log) {
    std::cerr << "[uart] open failed: " << message << std::endl;
  }
}

void UartLink::record_short_write(std::size_t expected, std::size_t written)
{
  std::ostringstream message;
  message << "short write: expected " << expected << " bytes, wrote " << written;
  const auto text = message.str();
  const auto now = std::chrono::steady_clock::now();
  bool should_log = false;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.short_writes;
    ++stats_.write_errors;
    stats_.last_write_error = text;
    stats_.last_error_kind = "short_write";
    stats_.last_error_message = text;
    should_log =
      last_write_error_log_ == std::chrono::steady_clock::time_point::min() ||
      now - last_write_error_log_ >= kErrorLogInterval;
    if (should_log) {
      last_write_error_log_ = now;
    }
  }
  if (should_log) {
    std::cerr << "[uart] send failed: " << text << std::endl;
  }
}

void UartLink::record_tx_success(std::size_t bytes)
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  ++stats_.tx_packets;
  stats_.tx_bytes += bytes;
}

void UartLink::record_tx_simulated()
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  ++stats_.tx_simulated;
}

void UartLink::record_tx_dropped_closed()
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  ++stats_.tx_dropped_closed;
}

void UartLink::trim_pose_history_locked(std::deque<PoseSample> & history) const
{
  if (history.empty()) {
    return;
  }
  const auto newest = history.back().timestamp;
  const auto keep_after =
    newest - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
               std::chrono::duration<double>(pose_history_s_));
  while (history.size() > 1 && history.front().timestamp < keep_after) {
    history.pop_front();
  }
}

double UartLink::effective_pose_lookup_gap_ms() const
{
  return pose_max_lookup_gap_ms_ + std::max(0.0, pose_transport_delay_ms_);
}

std::optional<PoseLookup> UartLink::lookup_pose_locked(
  const std::deque<PoseSample> & history, std::chrono::steady_clock::time_point query_time,
  const std::string & source) const
{
  if (history.empty()) {
    return std::nullopt;
  }

  const auto now = std::chrono::steady_clock::now();
  const auto feedback_age_ms =
    std::chrono::duration<double, std::milli>(now - history.back().timestamp).count();
  if (feedback_age_ms > pose_timeout_ms_) {
    return std::nullopt;
  }

  auto make_nearest = [&](const PoseSample & sample, double query_age_ms) {
    PoseLookup lookup;
    lookup.valid = true;
    lookup.has_quaternion = sample.has_quaternion;
    lookup.quaternion = sample.quaternion;
    lookup.yaw_deg = sample.yaw_deg;
    lookup.pitch_deg = sample.pitch_deg;
    lookup.source = source;
    lookup.mode = "nearest";
    lookup.query_age_ms = query_age_ms;
    lookup.feedback_age_ms = feedback_age_ms;
    return lookup;
  };

  if (history.size() == 1) {
    const auto query_age_ms =
      std::abs(std::chrono::duration<double, std::milli>(history.front().timestamp - query_time).count());
    if (query_age_ms > effective_pose_lookup_gap_ms()) {
      return std::nullopt;
    }
    return make_nearest(history.front(), query_age_ms);
  }

  if (query_time <= history.front().timestamp) {
    const auto query_age_ms =
      std::abs(std::chrono::duration<double, std::milli>(history.front().timestamp - query_time).count());
    if (query_age_ms > effective_pose_lookup_gap_ms()) {
      return std::nullopt;
    }
    return make_nearest(history.front(), query_age_ms);
  }

  if (query_time >= history.back().timestamp) {
    const auto query_age_ms =
      std::abs(std::chrono::duration<double, std::milli>(query_time - history.back().timestamp).count());
    if (query_age_ms > effective_pose_lookup_gap_ms()) {
      return std::nullopt;
    }
    return make_nearest(history.back(), query_age_ms);
  }

  const auto upper = std::lower_bound(
    history.begin(), history.end(), query_time,
    [](const PoseSample & sample, const std::chrono::steady_clock::time_point & timestamp) {
      return sample.timestamp < timestamp;
    });
  if (upper == history.end()) {
    return std::nullopt;
  }
  if (upper == history.begin()) {
    return make_nearest(*upper, 0.0);
  }

  const auto lower = std::prev(upper);
  const auto dt_ms =
    std::chrono::duration<double, std::milli>(upper->timestamp - lower->timestamp).count();
  if (dt_ms <= 1e-6) {
    return make_nearest(*upper, 0.0);
  }

  const auto ratio = std::clamp(
    std::chrono::duration<double, std::milli>(query_time - lower->timestamp).count() / dt_ms, 0.0, 1.0);
  PoseLookup lookup;
  lookup.valid = true;
  lookup.has_quaternion = lower->has_quaternion && upper->has_quaternion;
  lookup.source = source;
  lookup.mode = "interp";
  lookup.query_age_ms = 0.0;
  lookup.feedback_age_ms = feedback_age_ms;
  if (lookup.has_quaternion) {
    lookup.quaternion = lower->quaternion.slerp(ratio, upper->quaternion).normalized();
    const auto [yaw_deg, pitch_deg] = quaternion_to_yaw_pitch_deg(lookup.quaternion);
    lookup.yaw_deg = yaw_deg;
    lookup.pitch_deg = pitch_deg;
  } else {
    lookup.yaw_deg = lerp_angle_deg(lower->yaw_deg, upper->yaw_deg, ratio);
    lookup.pitch_deg = lower->pitch_deg + (upper->pitch_deg - lower->pitch_deg) * ratio;
  }
  return lookup;
}

void UartLink::push_legacy_pose_sample(const PoseSample & sample)
{
  std::lock_guard<std::mutex> lock(pose_mutex_);
  legacy_pose_history_.push_back(sample);
  trim_pose_history_locked(legacy_pose_history_);
}

void UartLink::push_imu_pose_sample(const PoseSample & sample)
{
  std::lock_guard<std::mutex> lock(pose_mutex_);
  imu_pose_history_.push_back(sample);
  trim_pose_history_locked(imu_pose_history_);
}

void UartLink::init_serial_dump(const std::string & config_path, const YAML::Node & yaml)
{
  const auto serial_dump = yaml["serial_dump"];
  serial_dump_enabled_ = serial_dump && serial_dump["enabled"] && serial_dump["enabled"].as<bool>();
  if (!serial_dump_enabled_) {
    return;
  }

  serial_dump_flush_interval_ = std::max(
    1, serial_dump["flush_interval"] ? serial_dump["flush_interval"].as<int>() : 20);
  const auto rx_csv_path =
    serial_dump["rx_csv_path"] ? resolve_path(config_path, serial_dump["rx_csv_path"].as<std::string>()) : "";
  const auto tx_csv_path =
    serial_dump["tx_csv_path"] ? resolve_path(config_path, serial_dump["tx_csv_path"].as<std::string>()) : "";
  if (rx_csv_path.empty() || tx_csv_path.empty()) {
    serial_dump_enabled_ = false;
    std::cerr << "[serial_dump] disabled: rx_csv_path or tx_csv_path is empty" << std::endl;
    return;
  }

  try {
    const auto rx_parent = std::filesystem::path(rx_csv_path).parent_path();
    if (!rx_parent.empty()) {
      std::filesystem::create_directories(rx_parent);
    }
    const auto tx_parent = std::filesystem::path(tx_csv_path).parent_path();
    if (!tx_parent.empty()) {
      std::filesystem::create_directories(tx_parent);
    }

    rx_dump_stream_.open(rx_csv_path, std::ios::out | std::ios::trunc);
    tx_dump_stream_.open(tx_csv_path, std::ios::out | std::ios::trunc);
    if (!rx_dump_stream_.is_open() || !tx_dump_stream_.is_open()) {
      serial_dump_enabled_ = false;
      std::cerr << "[serial_dump] failed to open rx/tx csv files" << std::endl;
      return;
    }

    rx_dump_stream_
      << "host_timestamp_s,direction,packet_kind,packet_size,valid,mode,shoot,yaw_deg,pitch_deg,"
      << "yaw_rate_dps,pitch_rate_dps,board_time_ms,has_quaternion,payload_hex\n";
    tx_dump_stream_
      << "host_timestamp_s,direction,simulated,packet_size,has_target,fire,yaw_deg,pitch_deg,armor_x,armor_y,"
      << "payload_hex\n";
    std::cout << "[serial_dump] enabled" << std::endl;
  } catch (const std::exception & e) {
    serial_dump_enabled_ = false;
    std::cerr << "[serial_dump] failed to initialize: " << e.what() << std::endl;
  }
}

void UartLink::flush_serial_dump_locked()
{
  if (!serial_dump_enabled_) {
    return;
  }
  if (rx_dump_stream_.is_open()) {
    rx_dump_stream_.flush();
  }
  if (tx_dump_stream_.is_open()) {
    tx_dump_stream_.flush();
  }
  rx_dump_pending_writes_ = 0;
  tx_dump_pending_writes_ = 0;
}

void UartLink::log_rx_packet(
  std::chrono::steady_clock::time_point timestamp, const std::string & packet_kind,
  const std::uint8_t * payload, size_t payload_size, bool valid, std::uint8_t mode, bool shoot,
  double yaw_deg, double pitch_deg, double yaw_rate_dps, double pitch_rate_dps,
  std::optional<std::uint32_t> board_time_ms, bool has_quaternion)
{
  if (!serial_dump_enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(dump_mutex_);
  if (!rx_dump_stream_.is_open()) {
    return;
  }
  rx_dump_stream_ << timestamp_to_seconds(timestamp) << ",rx," << packet_kind << ',' << payload_size << ','
                  << valid << ',' << static_cast<int>(mode) << ',' << shoot << ',' << yaw_deg << ','
                  << pitch_deg << ',' << yaw_rate_dps << ',' << pitch_rate_dps << ',';
  if (board_time_ms.has_value()) {
    rx_dump_stream_ << board_time_ms.value();
  }
  rx_dump_stream_ << ',' << has_quaternion << ',' << bytes_to_hex(payload, payload_size) << '\n';
  ++rx_dump_pending_writes_;
  if (rx_dump_pending_writes_ >= serial_dump_flush_interval_) {
    flush_serial_dump_locked();
  }
}

void UartLink::log_tx_packet(
  std::chrono::steady_clock::time_point timestamp, const protocol::AimPacketCommand & command,
  const std::array<std::uint8_t, 16> & payload, const bool simulated)
{
  if (!serial_dump_enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(dump_mutex_);
  if (!tx_dump_stream_.is_open()) {
    return;
  }
  tx_dump_stream_ << timestamp_to_seconds(timestamp) << ",tx," << simulated << ',' << payload.size() << ','
                  << command.has_target << ',' << command.fire << ',' << command.yaw_deg << ','
                  << command.pitch_deg << ',' << command.armor_x << ',' << command.armor_y << ','
                  << bytes_to_hex(payload.data(), payload.size()) << '\n';
  ++tx_dump_pending_writes_;
  if (tx_dump_pending_writes_ >= serial_dump_flush_interval_) {
    flush_serial_dump_locked();
  }
}

std::string UartLink::resolve_path(const std::string & config_path, const std::string & raw_path)
{
  if (raw_path.empty()) {
    return raw_path;
  }
  const auto path = std::filesystem::path(raw_path);
  if (path.is_absolute()) {
    return path.string();
  }
  return (std::filesystem::path(config_path).parent_path() / path).lexically_normal().string();
}

double UartLink::timestamp_to_seconds(std::chrono::steady_clock::time_point timestamp)
{
  return std::chrono::duration<double>(timestamp.time_since_epoch()).count();
}

std::string UartLink::bytes_to_hex(const std::uint8_t * data, size_t size)
{
  if (data == nullptr || size == 0) {
    return "";
  }
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (size_t i = 0; i < size; ++i) {
    oss << std::setw(2) << static_cast<int>(data[i]);
  }
  return oss.str();
}

}  // namespace io
}  // namespace sf2
