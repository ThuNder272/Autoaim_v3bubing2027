#ifndef SF2_CPP__TRACKING__FIRE_CONTROLLER_HPP
#define SF2_CPP__TRACKING__FIRE_CONTROLLER_HPP

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "protocol/aim_world_types.hpp"

namespace sf2
{
namespace tracking
{

enum class FireState
{
  idle,
  tracking,
  shoot_now
};

struct FireDecision
{
  FireState state = FireState::idle;
  bool fire = false;
  bool enabled = false;
  std::string block_reason = "disabled";
  // V3 参考与当前姿态的跟踪误差；对准并稳定时应≈0。
  double yaw_error_deg = 0.0;
  double pitch_error_deg = 0.0;
  double yaw_error_rad = 0.0;
  double pitch_error_rad = 0.0;
  double center_delta_px = -1.0;
  double gimbal_rate_dps = -1.0;
  int stable_count = 0;
};

struct V3FireInput
{
  std::optional<protocol::GimbalReference> reference;
  std::optional<protocol::GimbalState> state;
  std::optional<std::uint16_t> state_sequence;
  std::optional<std::uint16_t> command_sequence;
  std::chrono::steady_clock::time_point state_received_at =
    std::chrono::steady_clock::time_point::min();
  bool clock_sync_valid = false;
  bool reference_sent = false;
  int target_id = -1;
  std::optional<double> target_distance_m;
};

class FireController
{
public:
  explicit FireController(const std::string & config_path);

  FireDecision decide_v3(
    const V3FireInput & input, std::chrono::steady_clock::time_point now);
  bool v3_fire_safe(
    const V3FireInput & input, std::chrono::steady_clock::time_point now) const;
  void reset_v3();

  static const char * state_name(FireState state);

private:
  bool enabled_ = false;
  int stable_frames_ = 3;
  double yaw_tolerance_rad_ = 0.0;
  double yaw_tolerance_m_ = 0.0;
  double tolerance_max_distance_m_ = 5.0;
  double pitch_tolerance_rad_ = 0.0;
  double max_gimbal_rate_rad_s_ = 0.0;
  std::uint16_t v3_state_timeout_ms_ = 50;

  int v3_stable_count_ = 0;
  std::optional<std::uint16_t> v3_last_state_sequence_;
  std::optional<std::uint16_t> v3_last_command_sequence_;
  std::optional<std::uint32_t> v3_last_reference_time_ec_us_;
  std::optional<std::uint16_t> v3_pose_epoch_;
  std::optional<int> v3_target_id_;

  double effective_yaw_tolerance_rad(std::optional<double> target_distance_m) const;
  void reset_v3_stability();
};

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__FIRE_CONTROLLER_HPP
