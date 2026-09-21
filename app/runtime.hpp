#ifndef SF2_CPP__APP__RUNTIME_HPP
#define SF2_CPP__APP__RUNTIME_HPP

#include <chrono>
#include <cstdint>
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
#include "app/yaw_continuity.hpp"
#include "io/daheng_camera.hpp"
#include "io/uart_link.hpp"
#include "protocol/armor_packet.hpp"
#include "tracking/auto_aim_bridge.hpp"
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
  LatencyPlotConfig latency_viz;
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
  io::UartLink uart_;
  vision::YoloDetector detector_;
  tracking::AutoAimBridge bridge_;
  tracking::FireController fire_controller_;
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
