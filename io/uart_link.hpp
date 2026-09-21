#ifndef SF2_CPP__IO__UART_LINK_HPP
#define SF2_CPP__IO__UART_LINK_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "protocol/armor_packet.hpp"
#include "protocol/ec_uart_stream_parser.hpp"

namespace serial
{
class Serial;
}

namespace sf2
{
namespace io
{

struct Feedback
{
  bool valid = false;
  uint8_t mode = 0;
  bool shoot = false;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  double yaw_rate_dps = 0.0;
  double pitch_rate_dps = 0.0;
  bool has_quaternion = false;
  Eigen::Quaterniond quaternion = Eigen::Quaterniond::Identity();
  std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::time_point::min();
};

struct PoseLookup
{
  bool valid = false;
  bool has_quaternion = false;
  Eigen::Quaterniond quaternion = Eigen::Quaterniond::Identity();
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  std::string source = "none";
  std::string mode = "none";
  double query_age_ms = -1.0;
  double feedback_age_ms = -1.0;
};

struct UartStats
{
  std::uint64_t rx_bytes = 0;
  std::uint64_t tx_bytes = 0;
  std::uint64_t tx_packets = 0;
  std::uint64_t tx_simulated = 0;
  std::uint64_t tx_dropped_closed = 0;
  std::uint64_t short_writes = 0;
  std::uint64_t write_errors = 0;
  std::uint64_t read_errors = 0;
  std::uint64_t available_errors = 0;
  std::uint64_t data_read_errors = 0;
  std::uint64_t open_errors = 0;
  std::uint64_t legacy_valid_frames = 0;
  std::uint64_t legacy_invalid_frames = 0;
  std::uint64_t latency_valid_frames = 0;
  std::uint64_t latency_invalid_frames = 0;
  std::uint64_t debug_valid_frames = 0;
  std::uint64_t debug_invalid_frames = 0;
  std::uint64_t noise_bytes = 0;
  std::uint64_t buffered_bytes = 0;
  std::uint64_t duplicate_latency_echoes = 0;
  std::uint64_t out_of_window_latency_echoes = 0;
  std::string last_error_kind;
  std::string last_error_message;
  std::string last_read_error;
  std::string last_write_error;
  std::string last_open_error;
};

class UartLink
{
public:
  explicit UartLink(const std::string & config_path);
  ~UartLink();

  bool is_open() const;
  bool feedback_fresh() const;
  bool legacy_feedback_fresh() const;
  bool latency_echo_fresh() const;
  bool pose_feedback_fresh() const;
  Feedback latest_feedback() const;
  std::optional<protocol::DebugTelemetryPacket> latest_debug_telemetry() const;
  bool debug_telemetry_fresh() const;
  UartStats stats() const;
  std::optional<PoseLookup> pose_at(std::chrono::steady_clock::time_point query_time) const;
  void send(const protocol::AimPacketCommand & command);
  double bullet_speed() const;
  bool simulate_feedback() const;
  // Returns the most recent estimated one-way transport latency in milliseconds,
  // or -1.0 if no valid measurement is available yet (requires EC firmware to
  // echo the vision TX timestamp back in the IMU feedback packet).
  double latest_latency_ms() const;

private:
  std::string port_;
  bool auto_port_ = false;
  int baud_ = 115200;
  double send_interval_s_ = 0.0;
  double angle_scale_ = 100.0;
  bool simulate_feedback_ = false;
  bool tx_invert_yaw_ = true;
  bool tx_invert_pitch_ = false;
  bool rx_invert_yaw_ = false;
  bool rx_invert_pitch_ = false;
  // Legacy EC pitch is also used as a camera pose. Some EC firmwares report
  // mechanical pitch with the opposite sign from the solver's rotation convention.
  bool pose_invert_pitch_ = false;
  int feedback_timeout_ms_ = 200;
  double pose_history_s_ = 1.0;
  int pose_timeout_ms_ = 200;
  double pose_max_lookup_gap_ms_ = 12.0;
  double pose_transport_delay_ms_ = 0.0;
  bool pose_prefer_quaternion_ = true;
  double fixed_bullet_speed_ = 27.0;
  bool serial_dump_enabled_ = false;
  int serial_dump_flush_interval_ = 20;
  int rx_dump_pending_writes_ = 0;
  int tx_dump_pending_writes_ = 0;
  std::ofstream rx_dump_stream_;
  std::ofstream tx_dump_stream_;

  struct PoseSample
  {
    std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::time_point::min();
    bool has_quaternion = false;
    Eigen::Quaterniond quaternion = Eigen::Quaterniond::Identity();
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
  };

  mutable std::mutex feedback_mutex_;
  Feedback feedback_;

  mutable std::mutex pose_mutex_;
  std::deque<PoseSample> legacy_pose_history_;
  std::deque<PoseSample> imu_pose_history_;

  mutable std::mutex serial_mutex_;
  mutable std::mutex dump_mutex_;
  std::unique_ptr<serial::Serial> serial_;

  std::thread read_thread_;
  std::atomic<bool> stop_ {false};
  protocol::EcUartStreamParser parser_;
  protocol::ParserStats parser_stats_snapshot_;
  std::atomic<std::uint64_t> connection_generation_ {0};
  std::uint64_t parser_generation_ = 0;
  mutable std::mutex tx_timing_mutex_;
  std::chrono::steady_clock::time_point last_tx_time_ = std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point last_open_attempt_ =
    std::chrono::steady_clock::time_point::min();

  void try_open();
  void read_loop();
  void process_legacy_frame(
    const protocol::LegacyFeedbackPacket & packet,
    std::chrono::steady_clock::time_point received_at);
  void process_latency_frame(
    const protocol::LatencyEchoPacket & packet,
    std::chrono::steady_clock::time_point received_at);
  void process_debug_frame(
    const protocol::DebugTelemetryPacket & packet,
    std::chrono::steady_clock::time_point received_at);
  void update_parser_stats();
  void request_parser_reset();
  void apply_pending_parser_reset();
  void record_read_error(const std::string & stage, const std::string & message);
  void record_write_error(const std::string & message);
  void record_open_error(const std::string & message);
  void record_short_write(std::size_t expected, std::size_t written);
  void record_tx_success(std::size_t bytes);
  void record_tx_simulated();
  void record_tx_dropped_closed();
  void trim_pose_history_locked(std::deque<PoseSample> & history) const;
  double effective_pose_lookup_gap_ms() const;
  std::optional<PoseLookup> lookup_pose_locked(
    const std::deque<PoseSample> & history, std::chrono::steady_clock::time_point query_time,
    const std::string & source) const;
  void push_legacy_pose_sample(const PoseSample & sample);
  void push_imu_pose_sample(const PoseSample & sample);
  void init_serial_dump(const std::string & config_path, const YAML::Node & yaml);
  void flush_serial_dump_locked();
  void log_rx_packet(
    std::chrono::steady_clock::time_point timestamp, const std::string & packet_kind,
    const std::uint8_t * payload, size_t payload_size, bool valid, std::uint8_t mode, bool shoot,
    double yaw_deg, double pitch_deg, double yaw_rate_dps, double pitch_rate_dps,
    std::optional<std::uint32_t> board_time_ms, bool has_quaternion);
  void log_tx_packet(
    std::chrono::steady_clock::time_point timestamp, const protocol::AimPacketCommand & command,
    const std::array<std::uint8_t, 16> & payload, bool simulated);

  mutable std::mutex latency_mutex_;
  double latest_latency_ms_ = -1.0;
  bool latency_echo_valid_ = false;
  std::uint32_t last_latency_echo_timestamp_ms_ = 0;
  std::chrono::steady_clock::time_point latency_echo_received_at_ =
    std::chrono::steady_clock::time_point::min();

  mutable std::mutex debug_mutex_;
  std::optional<protocol::DebugTelemetryPacket> latest_debug_;
  std::chrono::steady_clock::time_point debug_received_at_ =
    std::chrono::steady_clock::time_point::min();

  mutable std::mutex stats_mutex_;
  UartStats stats_;
  std::chrono::steady_clock::time_point last_read_error_log_ =
    std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point last_write_error_log_ =
    std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point last_open_error_log_ =
    std::chrono::steady_clock::time_point::min();
  static std::string resolve_path(const std::string & config_path, const std::string & raw_path);
  static double timestamp_to_seconds(std::chrono::steady_clock::time_point timestamp);
  static std::string bytes_to_hex(const std::uint8_t * data, size_t size);

};

}  // namespace io
}  // namespace sf2

#endif  // SF2_CPP__IO__UART_LINK_HPP
