#ifndef SF2_CPP__APP__RUNTIME_HPP
#define SF2_CPP__APP__RUNTIME_HPP

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "app/debug_frame_state.hpp"
#include "app/display.hpp"
#include "app/frame_trace.hpp"
#include "app/latency_plot.hpp"
#include "app/profiler.hpp"
#include "app/session_recorder.hpp"
#include "app/uart_command_policy.hpp"
#include "app/v3_command_publisher.hpp"
#include "app/yaw_continuity.hpp"
#include "io/daheng_camera.hpp"
#include "io/gimbal_v3_link.hpp"
#include "io/uart_link.hpp"
#include "protocol/armor_packet.hpp"
#include "protocol/gimbal_v3.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "tracking/bridge_config.hpp"
#include "tracking/fire_controller.hpp"
#include "vision/detection_types.hpp"
#include "vision/yolo_detector.hpp"

namespace sf2
{
namespace app
{

struct RuntimeConfig
{
  bool show_window = true;
  std::string window_name = "specific_fire_2_cpp";
  int max_frames = 0;
  bool show_tx = true;
  bool show_debug_text = true;
  bool profile_timing = false;
  int profile_interval = 60;
  int lost_threshold = 5;
  double pose_time_offset_ms = 0.0;
  double uart_max_step_yaw_deg = -1.0;
  double uart_max_step_pitch_deg = -1.0;
  double uart_deadzone_yaw_deg = 0.0;
  double uart_deadzone_pitch_deg = 0.0;
  bool no_target_scan = false;
  YawControlMode yaw_control_mode = YawControlMode::LegacyBangBang;
  tracking::config::SerialProtocol serial_protocol =
    tracking::config::SerialProtocol::legacy_relative_v1;
  bool require_quaternion = false;
  bool v3_control_enable = false;
  std::string serial_port;
  int serial_baud = 115200;
  std::uint16_t v3_state_timeout_ms = 50;
  double fixed_bullet_speed_m_s = 27.0;
  LatencyPlotConfig latency_viz;
};

class V3RuntimePolicy
{
public:
  V3RuntimePolicy(bool v3_control_enable, std::uint16_t state_timeout_ms);

  bool control_enable(bool requested) const;
  std::optional<io::GimbalV3Pose> frame_pose(
    const io::GimbalV3Link & link, std::uint32_t frame_vision_time_us) const;
  static std::uint32_t reference_vision_time_us(
    const tracking::TrackResult & result, std::uint32_t frame_vision_time_us);
  bool fire_allowed(
    const protocol::GimbalState & state, const protocol::GimbalReference & reference,
    bool state_fresh, bool clock_sync_valid) const;
  bool pose_usable(
    const std::optional<io::GimbalV3Pose> & pose,
    const std::optional<protocol::GimbalState> & state, bool state_fresh,
    bool clock_sync_valid) const;
  protocol::GimbalReference apply_output_policy(
    protocol::GimbalReference reference, bool fire_allowed) const;
  protocol::GimbalReference make_state_hold(const protocol::GimbalState & state) const;

private:
  bool v3_control_enable_ = false;
  std::uint16_t state_timeout_ms_ = 50;
};

class Runtime
{
public:
  explicit Runtime(
    const std::string & config_path, const std::string & enemy_color_override = "");
  int run();

private:
  std::string config_path_;
  RuntimeConfig config_;
  io::DahengCamera camera_;
  std::unique_ptr<io::UartLink> uart_;
  std::unique_ptr<io::GimbalV3Link> gimbal_v3_;
  V3RuntimePolicy v3_policy_;
  vision::YoloDetector detector_;
  tracking::AutoAimBridge bridge_;
  tracking::FireController fire_controller_;
  std::unique_ptr<V3CommandPublisher> v3_publisher_;
  FrameTraceWriter trace_writer_;
  SessionRecorder session_recorder_;
  LatencyPlot latency_plot_;

  std::uint64_t frame_index_ = 0;
  int lost_count_ = 0;
  bool has_valid_command_ = false;
  std::optional<protocol::AimPacketCommand> last_wire_command_;
  FrameProfiler profiler_;
  // yaw 水平移动连续性监测(滚动 2s 窗口,指标见 YawContinuityStats)
  app::YawContinuityMonitor yaw_continuity_;

  RuntimeConfig load_config(const std::string & config_path) const;
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__RUNTIME_HPP
