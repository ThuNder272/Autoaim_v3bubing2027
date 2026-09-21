#include "app/uart_command_policy.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sf2
{
namespace app
{
namespace
{
double wrap_deg(double angle_deg)
{
  while (angle_deg > 180.0) {
    angle_deg -= 360.0;
  }
  while (angle_deg < -180.0) {
    angle_deg += 360.0;
  }
  return angle_deg;
}

double slew_toward(double last_deg, double desired_deg, double max_step_deg, double deadzone_deg)
{
  const double delta = wrap_deg(desired_deg - last_deg);
  if (deadzone_deg > 0.0 && std::abs(delta) <= deadzone_deg) {
    return last_deg;
  }
  if (!(max_step_deg > 0.0)) {
    return desired_deg;
  }
  const double limited = std::clamp(delta, -max_step_deg, max_step_deg);
  return wrap_deg(last_deg + limited);
}
}  // namespace

YawControlMode parse_yaw_control_mode(const std::string & value)
{
  if (value == "legacy_bangbang") {
    return YawControlMode::LegacyBangBang;
  }
  if (value == "relative_position") {
    return YawControlMode::RelativePosition;
  }
  throw std::invalid_argument("unknown serial.yaw_control_mode: " + value);
}

void validate_yaw_control_config(const YawControlMode mode, const bool no_target_scan)
{
  if (mode == YawControlMode::RelativePosition && no_target_scan) {
    throw std::invalid_argument(
      "serial.yaw_control_mode=relative_position conflicts with no_target_scan=true");
  }
}

bool should_retain_last_wire(const YawControlMode mode, const bool has_target)
{
  return has_target || mode == YawControlMode::RelativePosition;
}

bool has_executable_yaw_target(
  const YawControlMode mode, const bool packet_has_target, const bool aim_valid)
{
  if (mode == YawControlMode::RelativePosition) {
    return packet_has_target && aim_valid;
  }
  return packet_has_target;
}

protocol::AimPacketCommand apply_uart_command_policy(
  const protocol::AimPacketCommand & command, const UartCommandState state,
  const int frame_width, const int frame_height,
  const std::optional<protocol::AimPacketCommand> & last_wire, const UartCommandLimits limits)
{
  if (
    limits.yaw_control_mode == YawControlMode::RelativePosition &&
    state != UartCommandState::Tracking)
  {
    auto wire_command = command;
    // This EC counts every aim_ready=0 control tick toward its scan transition
    // and does not clear that count when tracking resumes. Keep brief visual
    // dropouts in lock mode; only the sustained NoTarget state should start scan.
    wire_command.has_target = state == UartCommandState::Hold;
    wire_command.fire = false;
    wire_command.yaw_deg = 0.0;
    wire_command.pitch_deg = 0.0;
    wire_command.armor_x = frame_width / 2;
    wire_command.armor_y = frame_height / 2;
    return wire_command;
  }

  if (state == UartCommandState::NoTarget) {
    // 两种无目标行为(2026-09-13 实测定案):
    //  - scan(no_target_scan=true): has_target=0 + 全零。EC 进自身扫描模式
    //    (yaw 摆动+pitch 点头)。旧失控的燃料是"非零姿态回显被吸进扫描包络",
    //    全零不回显任何姿态,包络不会发大。哨兵找目标用这个。
    //  - brake(默认): has_target=1 + 零指令,原地刹停待命(不动)。
    auto wire_command = command;
    wire_command.fire = false;
    wire_command.yaw_deg = 0.0;
    wire_command.pitch_deg = 0.0;
    wire_command.armor_x = frame_width / 2;
    wire_command.armor_y = frame_height / 2;
    wire_command.has_target = !limits.no_target_scan;
    return wire_command;
  }

  auto wire_command = command;
  if (state == UartCommandState::Hold) {
    // 这台 EC 的执行语义是 |cmd| 超过死区就持续旋转,收到小指令/零才停。
    // 检测丢失期间若重放上一条旋转指令,云台会在失明状态下冲过目标
    // (实测连转 20+ 度直到目标出画面),因此 Hold 立刻发零刹停;
    // 保持 has_target=1 让 EC 停在原地待命而不是切去巡逻。
    wire_command.has_target = true;
    wire_command.fire = false;
    wire_command.yaw_deg = 0.0;
    wire_command.pitch_deg = 0.0;
    wire_command.armor_x = frame_width / 2;
    wire_command.armor_y = frame_height / 2;
    return wire_command;
  }

  if (last_wire.has_value()) {
    wire_command.yaw_deg = slew_toward(
      last_wire->yaw_deg, command.yaw_deg, limits.max_step_yaw_deg, limits.deadzone_yaw_deg);
    wire_command.pitch_deg = slew_toward(
      last_wire->pitch_deg, command.pitch_deg, limits.max_step_pitch_deg,
      limits.deadzone_pitch_deg);
  }
  return wire_command;
}

}  // namespace app
}  // namespace sf2
