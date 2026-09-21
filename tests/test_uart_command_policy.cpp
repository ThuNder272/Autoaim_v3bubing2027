#include <gtest/gtest.h>

#include "app/uart_command_policy.hpp"
#include "protocol/armor_packet.hpp"

#include <array>

namespace
{

using sf2::app::UartCommandState;
using sf2::app::YawControlMode;
using sf2::app::apply_uart_command_policy;
using sf2::app::has_executable_yaw_target;
using sf2::app::parse_yaw_control_mode;
using sf2::app::should_retain_last_wire;
using sf2::app::validate_yaw_control_config;
using sf2::protocol::AimPacketCommand;

AimPacketCommand sample_command()
{
  AimPacketCommand command;
  command.yaw_deg = 12.5;
  command.pitch_deg = -3.25;
  command.armor_x = 271;
  command.armor_y = 193;
  command.has_target = true;
  command.fire = true;
  command.tx_timestamp_ms = 1234;
  return command;
}

TEST(UartCommandPolicy, ParsesYawControlModeNames)
{
  EXPECT_EQ(parse_yaw_control_mode("legacy_bangbang"), YawControlMode::LegacyBangBang);
  EXPECT_EQ(parse_yaw_control_mode("relative_position"), YawControlMode::RelativePosition);
}

TEST(UartCommandPolicy, RejectsUnknownYawControlMode)
{
  EXPECT_THROW(parse_yaw_control_mode("absolute"), std::invalid_argument);
}

TEST(UartCommandPolicy, RelativePositionRejectsLegacyNoTargetScan)
{
  EXPECT_THROW(
    validate_yaw_control_config(YawControlMode::RelativePosition, true),
    std::invalid_argument);
  EXPECT_NO_THROW(validate_yaw_control_config(YawControlMode::RelativePosition, false));
  EXPECT_NO_THROW(validate_yaw_control_config(YawControlMode::LegacyBangBang, true));
}

TEST(UartCommandPolicy, RelativePositionRetainsInvalidWireForContinuousYawHistory)
{
  EXPECT_TRUE(should_retain_last_wire(YawControlMode::RelativePosition, false));
  EXPECT_TRUE(should_retain_last_wire(YawControlMode::RelativePosition, true));
  EXPECT_FALSE(should_retain_last_wire(YawControlMode::LegacyBangBang, false));
  EXPECT_TRUE(should_retain_last_wire(YawControlMode::LegacyBangBang, true));
}

TEST(UartCommandPolicy, RelativePositionRequiresCurrentValidAim)
{
  EXPECT_TRUE(has_executable_yaw_target(YawControlMode::RelativePosition, true, true));
  EXPECT_FALSE(has_executable_yaw_target(YawControlMode::RelativePosition, true, false));
  EXPECT_FALSE(has_executable_yaw_target(YawControlMode::RelativePosition, false, true));
  EXPECT_TRUE(has_executable_yaw_target(YawControlMode::LegacyBangBang, true, false));
}

TEST(UartCommandPolicy, TrackingPreservesFireControllerCommand)
{
  const auto command = sample_command();

  const auto wire =
    apply_uart_command_policy(command, UartCommandState::Tracking, 640, 480);

  EXPECT_DOUBLE_EQ(wire.yaw_deg, command.yaw_deg);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, command.pitch_deg);
  EXPECT_EQ(wire.armor_x, command.armor_x);
  EXPECT_EQ(wire.armor_y, command.armor_y);
  EXPECT_TRUE(wire.has_target);
  EXPECT_TRUE(wire.fire);
  EXPECT_EQ(wire.tx_timestamp_ms, command.tx_timestamp_ms);
}

TEST(UartCommandPolicy, TrackingPreservesFireControllerInhibit)
{
  auto command = sample_command();
  command.fire = false;

  const auto wire =
    apply_uart_command_policy(command, UartCommandState::Tracking, 640, 480);

  EXPECT_FALSE(wire.fire);
}

TEST(UartCommandPolicy, HoldStopsGimbalInsteadOfReplayingLastAim)
{
  // 这台 EC 的执行语义:|cmd|>死区就连续旋转,直到收到小指令/零才停。
  // 检测丢失(Hold)期间重放上一条旋转指令会让云台在失明状态下冲过目标,
  // 因此 Hold 必须立刻发零刹停,保持 has_target=1 让 EC 处于待命。
  const auto last_valid = sample_command();
  AimPacketCommand lost;
  lost.has_target = false;
  lost.yaw_deg = 0.0;
  lost.pitch_deg = 0.0;

  const auto wire = apply_uart_command_policy(
    lost, UartCommandState::Hold, 640, 480, last_valid);

  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
  EXPECT_EQ(wire.armor_x, 320);
  EXPECT_EQ(wire.armor_y, 240);
  EXPECT_TRUE(wire.has_target);
  EXPECT_FALSE(wire.fire);
  EXPECT_EQ(wire.tx_timestamp_ms, lost.tx_timestamp_ms);
}

TEST(UartCommandPolicy, RelativePositionHoldKeepsLockModeAndBrakes)
{
  const auto last_valid = sample_command();
  AimPacketCommand lost;
  lost.has_target = false;

  sf2::app::UartCommandLimits limits;
  limits.yaw_control_mode = YawControlMode::RelativePosition;
  const auto wire = apply_uart_command_policy(
    lost, UartCommandState::Hold, 640, 480, last_valid, limits);

  EXPECT_TRUE(wire.has_target);
  EXPECT_FALSE(wire.fire);
  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
  EXPECT_EQ(wire.armor_x, 320);
  EXPECT_EQ(wire.armor_y, 240);
}

TEST(UartCommandPolicy, TrackingSlewLimitsYawAndPitchSteps)
{
  auto last = sample_command();
  last.yaw_deg = 0.0;
  last.pitch_deg = 0.0;
  auto desired = sample_command();
  desired.yaw_deg = 12.5;
  desired.pitch_deg = -8.0;

  sf2::app::UartCommandLimits limits;
  limits.max_step_yaw_deg = 0.5;
  limits.max_step_pitch_deg = 0.4;

  const auto wire = apply_uart_command_policy(
    desired, UartCommandState::Tracking, 640, 480, last, limits);

  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.5);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, -0.4);
  EXPECT_TRUE(wire.has_target);
}

TEST(UartCommandPolicy, TrackingDeadzoneKeepsLastAim)
{
  auto last = sample_command();
  last.yaw_deg = 5.0;
  last.pitch_deg = 10.0;
  auto desired = sample_command();
  desired.yaw_deg = 5.4;
  desired.pitch_deg = 10.3;

  sf2::app::UartCommandLimits limits;
  limits.max_step_yaw_deg = 0.5;
  limits.max_step_pitch_deg = 0.4;
  limits.deadzone_yaw_deg = 1.0;
  limits.deadzone_pitch_deg = 1.0;

  const auto wire = apply_uart_command_policy(
    desired, UartCommandState::Tracking, 640, 480, last, limits);

  EXPECT_DOUBLE_EQ(wire.yaw_deg, 5.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 10.0);
}

TEST(UartCommandPolicy, TrackingSlewTakesShortestYawWrap)
{
  auto last = sample_command();
  last.yaw_deg = 170.0;
  auto desired = sample_command();
  desired.yaw_deg = -170.0;

  sf2::app::UartCommandLimits limits;
  limits.max_step_yaw_deg = 5.0;
  limits.max_step_pitch_deg = 10.0;

  const auto wire = apply_uart_command_policy(
    desired, UartCommandState::Tracking, 640, 480, last, limits);

  EXPECT_DOUBLE_EQ(wire.yaw_deg, 175.0);
}

TEST(UartCommandPolicy, NoTargetBrakesWithZeroCommandByDefault)
{
  // 2026-09 实测定案:NoTarget 默认 brake——has_target=1 + 全零原地刹停。
  // 旧"回显当前姿态"行为会把非零姿态吸进 EC 扫描包络,导致包络发大,已废弃。
  const auto command = sample_command();
  const auto wire =
    apply_uart_command_policy(command, UartCommandState::NoTarget, 640, 480);

  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
  EXPECT_EQ(wire.armor_x, 320);
  EXPECT_EQ(wire.armor_y, 240);
  EXPECT_TRUE(wire.has_target);
  EXPECT_FALSE(wire.fire);
}

TEST(UartCommandPolicy, NoTargetScanSendsZeroTargetFlag)
{
  // scan 模式:has_target=0 + 全零,EC 进自身扫描(摆动+点头)找目标。
  sf2::app::UartCommandLimits limits;
  limits.no_target_scan = true;

  const auto wire = apply_uart_command_policy(
    sample_command(), UartCommandState::NoTarget, 640, 480, std::nullopt, limits);

  EXPECT_FALSE(wire.has_target);
  EXPECT_FALSE(wire.fire);
  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
  EXPECT_EQ(wire.armor_x, 320);
  EXPECT_EQ(wire.armor_y, 240);
}

TEST(UartCommandPolicy, NoTargetDoesNotReuseLastAim)
{
  const auto last = sample_command();
  auto lost = sample_command();
  lost.has_target = false;
  lost.yaw_deg = 4.5;
  lost.pitch_deg = 18.0;
  lost.fire = true;

  const auto wire = apply_uart_command_policy(
    lost, UartCommandState::NoTarget, 640, 480, last);

  EXPECT_TRUE(wire.has_target);
  EXPECT_FALSE(wire.fire);
  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
}

TEST(UartCommandPolicy, RelativePositionNoTargetInvalidatesAndZerosCommand)
{
  const auto last = sample_command();
  auto lost = sample_command();
  lost.has_target = false;

  sf2::app::UartCommandLimits limits;
  limits.yaw_control_mode = YawControlMode::RelativePosition;
  const auto wire = apply_uart_command_policy(
    lost, UartCommandState::NoTarget, 640, 480, last, limits);

  EXPECT_FALSE(wire.has_target);
  EXPECT_FALSE(wire.fire);
  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
}

TEST(UartCommandPolicy, RelativePositionNoTargetWithoutHistoryUsesInvalidZeroPlaceholder)
{
  sf2::app::UartCommandLimits limits;
  limits.yaw_control_mode = YawControlMode::RelativePosition;
  const auto wire = apply_uart_command_policy(
    sample_command(), UartCommandState::NoTarget, 640, 480, std::nullopt, limits);

  EXPECT_FALSE(wire.has_target);
  EXPECT_FALSE(wire.fire);
  EXPECT_DOUBLE_EQ(wire.yaw_deg, 0.0);
  EXPECT_DOUBLE_EQ(wire.pitch_deg, 0.0);
}

TEST(UartCommandPolicy, TrackingThenHoldThenNoTargetHasExactWireBytes)
{
  const auto tracking =
    apply_uart_command_policy(sample_command(), UartCommandState::Tracking, 640, 480);
  const auto hold =
    apply_uart_command_policy(tracking, UartCommandState::Hold, 640, 480, tracking);
  const auto no_target_brake =
    apply_uart_command_policy(tracking, UartCommandState::NoTarget, 640, 480, tracking);
  const auto never_locked =
    apply_uart_command_policy(tracking, UartCommandState::NoTarget, 640, 480);
  sf2::app::UartCommandLimits scan_limits;
  scan_limits.no_target_scan = true;
  const auto no_target_scan = apply_uart_command_policy(
    tracking, UartCommandState::NoTarget, 640, 480, tracking, scan_limits);

  // Hold 与 brake 型 NoTarget 线上内容一致:has_target=1 + 零指令刹停待命。
  const std::array<std::uint8_t, 16> brake_bytes{
    0x43, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40,
    0x01, 0xF0, 0x00, 0xD2, 0x04, 0x00, 0x00, 0xFF};
  EXPECT_EQ(sf2::protocol::build_armor_packet(hold, 100.0), brake_bytes);
  EXPECT_EQ(sf2::protocol::build_armor_packet(no_target_brake, 100.0), brake_bytes);
  EXPECT_EQ(sf2::protocol::build_armor_packet(never_locked, 100.0), brake_bytes);

  // scan 型 NoTarget 仅 byte1(has_target)为 0,其余与 brake 相同。
  const std::array<std::uint8_t, 16> scan_bytes{
    0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40,
    0x01, 0xF0, 0x00, 0xD2, 0x04, 0x00, 0x00, 0xFF};
  EXPECT_EQ(sf2::protocol::build_armor_packet(no_target_scan, 100.0), scan_bytes);
}

}  // namespace
