#ifndef SF2_CPP__IO__GIMBAL_V3_LITE_RUNTIME_LINK_HPP
#define SF2_CPP__IO__GIMBAL_V3_LITE_RUNTIME_LINK_HPP

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "io/gimbal_v3_lite_link.hpp"
#include "protocol/aim_world_types.hpp"

namespace sf2::io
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
  bool interpolated = false;
};

struct GimbalV3LiteRuntimeCounters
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

enum class GimbalV3SendStatus {sent, rate_limited, canceled, unavailable, failed};

struct GimbalV3SendResult
{
  GimbalV3SendStatus status = GimbalV3SendStatus::failed;
  protocol::GimbalReference reference;
  std::uint16_t sequence = 0;
  double clock_offset_us = 0.0;
  double clock_rtt_us = 0.0;
  bool sent() const {return status == GimbalV3SendStatus::sent;}
};

// Runtime adapter between AimWorld tracking types and the only wire transport:
// V3-lite v1. It has no old-V3 codec dependency.
class GimbalV3LiteRuntimeLink
{
public:
  explicit GimbalV3LiteRuntimeLink(
    const std::string & device, int baud = 115200, bool invert_yaw = false);
  ~GimbalV3LiteRuntimeLink();
  GimbalV3LiteRuntimeLink(const GimbalV3LiteRuntimeLink &) = delete;
  GimbalV3LiteRuntimeLink & operator=(const GimbalV3LiteRuntimeLink &) = delete;

  bool send(protocol::GimbalReference reference, std::uint32_t vision_time_us);
  GimbalV3SendResult send_checked(
    protocol::GimbalReference reference, std::uint32_t vision_time_us,
    const std::function<bool()> & still_valid = {}, bool enforce_rate_limit = true);
  std::optional<GimbalV3Pose> pose_at(std::uint32_t vision_time_us) const;
  std::optional<protocol::GimbalState> latest_state() const;
  std::optional<GimbalV3StateSample> latest_state_sample() const;
  std::optional<GimbalV3StateSample> latest_tracking_sample() const;
  std::optional<protocol::ControlTelemetry> latest_telemetry() const;
  std::optional<GimbalV3TelemetrySample> latest_telemetry_sample() const;
  bool state_fresh() const;
  bool clock_sync_valid() const;
  std::uint64_t clock_sync_generation() const;
  std::int64_t clock_sync_remaining_us() const;
  std::optional<std::uint32_t> ec_time_for(std::uint32_t vision_time_us) const;
  double clock_offset_us() const;
  double clock_rtt_us() const;
  GimbalV3LiteRuntimeCounters counters() const;
  void stop_reader();

private:
  std::unique_ptr<GimbalV3LiteLink> lite_;
  bool invert_yaw_ = false;
  static protocol::GimbalState convert_state(const protocol::GimbalPoseState & state);
  static GimbalV3StateSample convert_sample(const GimbalV3LiteStateSample & sample);
};

}  // namespace sf2::io

#endif
