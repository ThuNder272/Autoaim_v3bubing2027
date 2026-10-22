#include <gtest/gtest.h>

#include <fstream>

#include "app/runtime.hpp"
#include "gimbal_v3_lite_wire.h"
#include "tracking/fire_controller.hpp"

TEST(V3LiteRuntimePolicy, RequiresFreshSynchronizedReadyAutoPose)
{
  sf2::app::V3RuntimePolicy policy(true, 50);
  sf2::protocol::GimbalState state;
  state.pose_epoch = 7;
  state.attitude_valid = true;
  state.control_mode = GIMBAL_V3_LITE_MODE_TRACK;
  state.status_flags =
    GIMBAL_V3_LITE_STATUS_IMU_VALID |
    GIMBAL_V3_LITE_STATUS_ZERO_READY |
    GIMBAL_V3_LITE_STATUS_AUTO_ENABLED;
  state.command_age_ms = 10;

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 7;
  reference.target_valid = true;
  reference.time_sync_valid = true;

  EXPECT_TRUE(policy.fire_allowed(state, reference, true, true));
  state.status_flags &= ~GIMBAL_V3_LITE_STATUS_ZERO_READY;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
  state.status_flags |= GIMBAL_V3_LITE_STATUS_ZERO_READY;
  state.control_mode = 4u;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
}

TEST(V3LiteRuntimePolicy, OutputGateCannotEnableDisabledControl)
{
  sf2::app::V3RuntimePolicy policy(false, 50);
  sf2::protocol::GimbalReference reference;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;

  const auto gated = policy.apply_output_policy(reference, true);
  EXPECT_FALSE(gated.control_enable);
  EXPECT_FALSE(gated.fire_request);
}

TEST(V3LiteRuntimePolicy, ProductionFireGateRejectsScan)
{
  const std::string config_path =
    std::string(::testing::TempDir()) + "/sf2_scan_fire_gate.yaml";
  {
    std::ofstream config(config_path);
    ASSERT_TRUE(config.good());
    config <<
      "serial:\n"
      "  state_timeout_ms: 50\n"
      "fire:\n"
      "  enabled: true\n"
      "  stable_frames: 1\n"
      "  yaw_tolerance_deg: 1.0\n"
      "  pitch_tolerance_deg: 1.0\n"
      "  max_gimbal_rate_dps: 10.0\n";
  }
  sf2::tracking::FireController controller(config_path);
  const auto now = std::chrono::steady_clock::now();

  sf2::protocol::GimbalReference reference;
  reference.pose_epoch = 7u;
  reference.target_valid = true;
  reference.time_sync_valid = true;

  sf2::protocol::GimbalState state;
  state.pose_epoch = reference.pose_epoch;
  state.attitude_valid = true;
  state.control_mode = GIMBAL_V3_LITE_MODE_TRACK;
  state.status_flags =
    GIMBAL_V3_LITE_STATUS_IMU_VALID |
    GIMBAL_V3_LITE_STATUS_ZERO_READY |
    GIMBAL_V3_LITE_STATUS_AUTO_ENABLED;
  state.last_command_sequence = 11u;
  state.command_age_ms = 10u;

  sf2::tracking::V3FireInput input;
  input.reference = reference;
  input.state = state;
  input.state_sequence = 12u;
  input.command_sequence = state.last_command_sequence;
  input.state_received_at = now;
  input.clock_sync_valid = true;
  input.reference_sent = true;
  input.target_id = 1;

  ASSERT_TRUE(controller.v3_fire_safe(input, now));
  input.state->control_mode = GIMBAL_V3_LITE_MODE_SCAN;
  EXPECT_FALSE(controller.v3_fire_safe(input, now));
}
