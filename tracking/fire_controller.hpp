#ifndef SF2_CPP__TRACKING__FIRE_CONTROLLER_HPP
#define SF2_CPP__TRACKING__FIRE_CONTROLLER_HPP

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "io/uart_link.hpp"
#include "protocol/armor_packet.hpp"
#include "protocol/gimbal_v3.hpp"
#include "tracking/auto_aim_bridge.hpp"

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
  // 剩余相对修正量(线上指令幅度):对准并稳定时应≈0。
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
};

class FireController
{
public:
  explicit FireController(const std::string & config_path);

  FireDecision decide(
    const TrackResult & track_result, const protocol::AimPacketCommand & packet_command,
    const io::Feedback & feedback, bool feedback_fresh, bool simulate_feedback, bool hold_active);

  FireDecision decide_v3(
    const V3FireInput & input, std::chrono::steady_clock::time_point now);
  bool v3_fire_safe(
    const V3FireInput & input, std::chrono::steady_clock::time_point now) const;
  void reset_v3();

  static const char * state_name(FireState state);

private:
  bool enabled_ = false;
  bool require_fresh_feedback_ = true;
  int stable_frames_ = 3;
  // 「已压靶」判据(方案 B, 2026-09-12):以剩余修正指令幅度为准——对准且
  // 静止时指令≈0;aim_center_delta_px 参考点是上一帧位置,静止目标恒≈0,
  // 框停在画面边缘也报"居中",不能用作门控(trace 实证)。
  double on_target_max_cmd_deg_ = 1.0;
  double max_gimbal_rate_dps_ = 10.0;
  double max_command_step_yaw_deg_ = 1.5;
  double max_command_step_pitch_deg_ = 1.0;
  double max_pnp_error_ = 1.0;
  double yaw_tolerance_rad_ = 0.0;
  double pitch_tolerance_rad_ = 0.0;
  double max_gimbal_rate_rad_s_ = 0.0;
  std::uint16_t v3_state_timeout_ms_ = 50;

  bool have_last_command_ = false;
  protocol::AimPacketCommand last_command_ {};
  int stable_count_ = 0;
  int v3_stable_count_ = 0;
  std::optional<std::uint16_t> v3_last_state_sequence_;
  std::optional<std::uint16_t> v3_last_command_sequence_;
  std::optional<std::uint32_t> v3_last_reference_time_ec_us_;
  std::optional<std::uint16_t> v3_pose_epoch_;
  std::optional<int> v3_target_id_;

  static double angle_diff_deg(double lhs, double rhs);
  void reset_v3_stability();
};

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__FIRE_CONTROLLER_HPP
