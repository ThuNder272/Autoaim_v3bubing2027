#include <gtest/gtest.h>

#include "io/uart_link.hpp"
#include "protocol/armor_packet.hpp"
#include "tracking/fire_controller.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

namespace
{

using sf2::io::Feedback;
using sf2::protocol::AimPacketCommand;
using sf2::tracking::FireController;
using sf2::tracking::FireDecision;
using sf2::tracking::TrackResult;

std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_fire_cfg_" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                     ".yaml");
  std::ofstream stream(path);
  stream << contents;
  return path.string();
}

TrackResult locked_track_result(const double center_delta_px)
{
  TrackResult track_result;
  track_result.targets.emplace_back();
  track_result.tracker_state = "tracking";
  track_result.aim_valid = true;
  track_result.aim_source = "current";
  track_result.aim_selected_armor_id = 3;
  track_result.tracker_confirmed_armor_id = 3;
  track_result.selected_observation_available = true;
  track_result.selected_observation_pnp_valid = true;
  track_result.selected_observation_pnp_error = 0.2;
  track_result.aim_center_delta_px = center_delta_px;
  return track_result;
}

AimPacketCommand on_target_command()
{
  AimPacketCommand command;
  command.has_target = true;
  command.yaw_deg = 0.2;
  command.pitch_deg = -0.1;
  return command;
}

Feedback settled_feedback()
{
  Feedback feedback;
  feedback.valid = true;
  feedback.yaw_deg = -137.0;
  feedback.pitch_deg = 8.0;
  feedback.yaw_rate_dps = 1.0;
  feedback.pitch_rate_dps = 0.5;
  return feedback;
}

FireDecision decide_once(
  FireController & controller, const double center_delta_px, const Feedback & feedback,
  const bool feedback_fresh = true, const bool hold_active = false)
{
  return controller.decide(
    locked_track_result(center_delta_px), on_target_command(), feedback, feedback_fresh, false,
    hold_active);
}

// 方案 B 判据:像素居中 + 云台静止 + stable_frames 连续保持 → 开火。
TEST(FireController, FiresAfterStableFramesWhenOnTargetAndSettled)
{
  const auto path = write_temp_yaml("fire:\n  enabled: true\n  stable_frames: 3\n");
  FireController controller(path);

  for (int i = 0; i < 2; ++i) {
    const auto decision = decide_once(controller, 8.0, settled_feedback());
    EXPECT_FALSE(decision.fire);
    EXPECT_EQ(decision.block_reason, "stable_frames");
  }
  const auto decision = decide_once(controller, 8.0, settled_feedback());
  EXPECT_TRUE(decision.fire);
  EXPECT_EQ(decision.block_reason, "ready");
  std::filesystem::remove(path);
}

// 回归:旧实现把相对指令与绝对编码反馈相减,|err|≈|云台绝对朝向|,
// 云台不指向自身零位时永远拦在 gimbal_error。新判据下任意绝对朝向
// 只要剩余指令小+静止即可开火。
TEST(FireController, AbsoluteFeedbackAngleDoesNotBlockFire)
{
  const auto path = write_temp_yaml("fire:\n  enabled: true\n  stable_frames: 1\n");
  FireController controller(path);

  auto feedback = settled_feedback();
  feedback.yaw_deg = 179.0;
  feedback.pitch_deg = -45.0;
  const auto decision = decide_once(controller, 5.0, feedback);
  EXPECT_TRUE(decision.fire);

  feedback.yaw_deg = 0.0;
  const auto centered = decide_once(controller, 5.0, feedback);
  EXPECT_TRUE(centered.fire);
  std::filesystem::remove(path);
}

TEST(FireController, BlocksWhenCorrectionCommandLarge)
{
  // 卡边/拉入未完成时指令恒非零(如软限位回退 +1.6°),必须拦截。
  const auto path = write_temp_yaml("fire:\n  enabled: true\n");
  FireController controller(path);

  AimPacketCommand off_center = on_target_command();
  off_center.pitch_deg = 3.3;
  for (int i = 0; i < 5; ++i) {
    const auto decision =
      controller.decide(locked_track_result(5.0), off_center, settled_feedback(), true, false, false);
    EXPECT_FALSE(decision.fire);
    EXPECT_EQ(decision.block_reason, "cmd_active");
  }
  std::filesystem::remove(path);
}

TEST(FireController, BlocksWhenGimbalMoving)
{
  const auto path = write_temp_yaml("fire:\n  enabled: true\n");
  FireController controller(path);

  auto feedback = settled_feedback();
  feedback.yaw_rate_dps = 40.0;
  for (int i = 0; i < 5; ++i) {
    const auto decision = decide_once(controller, 5.0, feedback);
    EXPECT_FALSE(decision.fire);
    EXPECT_EQ(decision.block_reason, "gimbal_moving");
  }
  std::filesystem::remove(path);
}

TEST(FireController, HoldAndStaleFeedbackAndDisabledBlockFire)
{
  const auto path = write_temp_yaml("fire:\n  enabled: true\n");
  FireController controller(path);

  const auto hold = decide_once(controller, 5.0, settled_feedback(), true, true);
  EXPECT_FALSE(hold.fire);
  EXPECT_EQ(hold.block_reason, "hold");

  const auto stale = decide_once(controller, 5.0, settled_feedback(), false, false);
  EXPECT_FALSE(stale.fire);
  EXPECT_EQ(stale.block_reason, "feedback_stale");
  std::filesystem::remove(path);

  const auto disabled_path = write_temp_yaml("fire:\n  enabled: false\n");
  FireController disabled(disabled_path);
  const auto idle = decide_once(disabled, 5.0, settled_feedback());
  EXPECT_FALSE(idle.enabled);
  EXPECT_FALSE(idle.fire);
  EXPECT_EQ(idle.block_reason, "disabled");
  std::filesystem::remove(disabled_path);
}

// err 字段现在的语义是剩余相对修正量,应等于线上指令幅度。
TEST(FireController, ReportsRemainingCommandAsError)
{
  const auto path = write_temp_yaml("fire:\n  enabled: true\n");
  FireController controller(path);
  const auto decision = decide_once(controller, 5.0, settled_feedback());
  EXPECT_DOUBLE_EQ(decision.yaw_error_deg, 0.2);
  EXPECT_DOUBLE_EQ(decision.pitch_error_deg, -0.1);
  EXPECT_DOUBLE_EQ(decision.center_delta_px, 5.0);
  EXPECT_DOUBLE_EQ(decision.gimbal_rate_dps, 1.0);
  std::filesystem::remove(path);
}

}  // namespace
