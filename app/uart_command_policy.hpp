#ifndef SF2_CPP__APP__UART_COMMAND_POLICY_HPP
#define SF2_CPP__APP__UART_COMMAND_POLICY_HPP

#include "protocol/armor_packet.hpp"

#include <optional>
#include <string>

namespace sf2
{
namespace app
{

enum class UartCommandState
{
  Tracking,
  Hold,
  NoTarget
};

enum class YawControlMode
{
  LegacyBangBang,
  RelativePosition
};

YawControlMode parse_yaw_control_mode(const std::string & value);
void validate_yaw_control_config(YawControlMode mode, bool no_target_scan);
bool should_retain_last_wire(YawControlMode mode, bool has_target);
bool has_executable_yaw_target(
  YawControlMode mode, bool packet_has_target, bool aim_valid);

struct UartCommandLimits
{
  double max_step_yaw_deg = -1.0;
  double max_step_pitch_deg = -1.0;
  double deadzone_yaw_deg = 0.0;
  double deadzone_pitch_deg = 0.0;
  // 仅 LegacyBangBang 使用: true=has_target=0+全零让旧 EC 扫描;
  // false=has_target=1+零让旧 EC 刹停。RelativePosition 禁止与 scan 同开。
  bool no_target_scan = false;
  YawControlMode yaw_control_mode = YawControlMode::LegacyBangBang;
};

protocol::AimPacketCommand apply_uart_command_policy(
  const protocol::AimPacketCommand & command, UartCommandState state,
  int frame_width, int frame_height,
  const std::optional<protocol::AimPacketCommand> & last_wire = {},
  UartCommandLimits limits = {});

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__UART_COMMAND_POLICY_HPP
