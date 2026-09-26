#ifndef SF2_CPP__IO__GIMBAL_V3_LINK_HPP
#define SF2_CPP__IO__GIMBAL_V3_LINK_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "gimbal_v3_wire.h"
#include "io/clock_sync_estimator.hpp"
#include "protocol/gimbal_v3.hpp"

namespace sf2
{
namespace io
{

struct GimbalV3Pose
{
  std::uint16_t pose_epoch = 0;
  std::uint32_t vision_time_us = 0;
  Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double pitch_down_rate_rad_s = 0.0;
  std::chrono::steady_clock::time_point received_at =
    std::chrono::steady_clock::time_point::min();
  std::uint64_t clock_generation = 0;
};

struct GimbalV3LinkCounters
{
  std::uint64_t rx_bytes = 0;
  std::uint64_t tx_bytes = 0;
  std::uint64_t reference_frames = 0;
  std::uint64_t sync_requests = 0;
  std::uint64_t sync_responses = 0;
  std::uint64_t state_frames = 0;
  std::uint64_t telemetry_frames = 0;
  std::uint64_t duplicate_state_frames = 0;
  std::uint64_t reordered_state_frames = 0;
  std::uint64_t invalid_state_frames = 0;
  std::uint64_t decode_invalid_state_frames = 0;
  std::uint64_t post_lock_unsynced_state_frames = 0;
  std::uint64_t unsafe_rejected_state_frames = 0;
  std::uint64_t invalid_quaternion_frames = 0;
  std::uint64_t invalid_telemetry_frames = 0;
  std::uint64_t invalid_sync_responses = 0;
  std::uint64_t parser_crc_errors = 0;
  std::uint64_t parser_length_errors = 0;
  std::uint64_t parser_version_errors = 0;
  std::uint64_t parser_tail_errors = 0;
  std::uint64_t rate_limited_references = 0;
  std::uint64_t write_errors = 0;
  std::uint64_t read_errors = 0;
  std::uint16_t last_reference_sequence = 0;
  std::vector<std::uint8_t> last_reference_bytes;
  std::string last_error;
};

struct GimbalV3StateSample
{
  protocol::GimbalState state;
  std::uint16_t sequence = 0;
  std::uint32_t vision_time_us = 0;
  std::chrono::steady_clock::time_point received_at =
    std::chrono::steady_clock::time_point::min();
};

struct GimbalV3TelemetrySample
{
  protocol::ControlTelemetry telemetry;
  std::uint16_t sequence = 0;
  std::chrono::steady_clock::time_point received_at =
    std::chrono::steady_clock::time_point::min();
};

enum class GimbalV3SendStatus
{
  sent,
  rate_limited,
  canceled,
  failed,
};

struct GimbalV3SendResult
{
  GimbalV3SendStatus status = GimbalV3SendStatus::failed;
  protocol::GimbalReference reference;
  std::uint16_t sequence = 0;
  double clock_offset_us = 0.0;
  double clock_rtt_us = 0.0;

  bool sent() const { return status == GimbalV3SendStatus::sent; }
};

class GimbalV3Link
{
public:
  explicit GimbalV3Link(const std::string & device, int baud = 115200);
  ~GimbalV3Link();

  GimbalV3Link(const GimbalV3Link &) = delete;
  GimbalV3Link & operator=(const GimbalV3Link &) = delete;

  bool send(protocol::GimbalReference reference, std::uint32_t vision_time_us);
  GimbalV3SendResult send_checked(
    protocol::GimbalReference reference, std::uint32_t vision_time_us,
    const std::function<bool()> & still_valid = {}, bool enforce_rate_limit = true);
  std::optional<GimbalV3Pose> pose_at(std::uint32_t vision_time_us) const;
  std::optional<protocol::GimbalState> latest_state() const;
  std::optional<GimbalV3StateSample> latest_state_sample() const;
  std::optional<protocol::ControlTelemetry> latest_telemetry() const;
  std::optional<GimbalV3TelemetrySample> latest_telemetry_sample() const;
  bool state_fresh() const;
  bool clock_sync_valid() const;
  std::uint64_t clock_sync_generation() const;
  std::int64_t clock_sync_remaining_us() const;
  std::optional<std::uint32_t> ec_time_for(std::uint32_t vision_time_us) const;
  double clock_offset_us() const;
  double clock_rtt_us() const;
  GimbalV3LinkCounters counters() const;
  // Join the receive thread before taking a final, immutable shadow audit snapshot.
  void stop_reader();

private:
  enum class WriteResult
  {
    success,
    canceled,
    failed,
  };

  int fd_ = -1;
  int baud_ = 115200;
  std::atomic<bool> stop_{false};
  std::thread reader_;
  mutable std::mutex tx_mutex_;
  mutable std::mutex sync_mutex_;
  mutable std::mutex state_mutex_;
  mutable std::mutex telemetry_mutex_;
  mutable std::mutex counters_mutex_;
  ClockSyncEstimator clock_sync_;
  std::deque<GimbalV3StateSample> states_;
  std::optional<protocol::GimbalState> latest_state_;
  std::optional<GimbalV3StateSample> latest_state_sample_;
  std::optional<protocol::ControlTelemetry> latest_telemetry_;
  std::optional<GimbalV3TelemetrySample> latest_telemetry_sample_;
  std::chrono::steady_clock::time_point latest_state_received_ =
    std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point last_reference_tx_ =
    std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point next_sync_ =
    std::chrono::steady_clock::time_point::min();
  std::uint16_t reference_sequence_ = 0;
  std::uint16_t sync_sequence_ = 0;
  std::uint16_t sync_id_ = 0;
  std::optional<std::uint16_t> last_state_sequence_;
  std::deque<std::pair<std::uint16_t, std::uint32_t>> pending_syncs_;
  gimbal_v3_parser_t parser_{};
  GimbalV3LinkCounters counters_;

  static std::uint32_t vision_now_us();
  static std::int64_t modular_delta(std::uint32_t later, std::uint32_t earlier);

  void read_loop();
  void maybe_send_sync();
  void process_frame(const gimbal_v3_frame_t & frame);
  void process_state(
    const gimbal_v3_frame_t & frame, std::chrono::steady_clock::time_point received_at);
  void process_telemetry(
    const gimbal_v3_frame_t & frame, std::chrono::steady_clock::time_point received_at);
  void process_sync_response(const gimbal_v3_frame_t & frame);
  WriteResult write_full_locked(
    const std::vector<std::uint8_t> & bytes, const char * purpose,
    std::chrono::milliseconds timeout,
    const std::function<bool()> & still_valid = {});
  void refresh_parser_counters();
  void record_error(const std::string & error, bool write_error);
};

}  // namespace io
}  // namespace sf2

#endif  // SF2_CPP__IO__GIMBAL_V3_LINK_HPP
