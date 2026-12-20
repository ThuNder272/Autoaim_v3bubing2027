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
#include "app/detection_broadcaster.hpp"
#include "app/display.hpp"
#include "app/frame_trace.hpp"
#include "app/latency_plot.hpp"
#include "app/profiler.hpp"
#include "app/session_recorder.hpp"
#include "app/v3_command_publisher.hpp"
#include "app/v3_tracking_session.hpp"
#include "io/daheng_camera.hpp"
#include "io/gimbal_v3_lite_runtime_link.hpp"
#include "protocol/aim_world_types.hpp"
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
  double window_scale = 2.0;
  int max_frames = 0;
  int display_stride = 1;
  bool show_tx = true;
  bool show_debug_text = true;
  bool show_model_plates = false;
  bool profile_timing = false;
  int profile_interval = 60;
  int lost_threshold = 5;
  tracking::config::SerialProtocol serial_protocol =
    tracking::config::SerialProtocol::absolute_inertial_v3_lite_v1;
  bool require_quaternion = false;
  bool v3_control_enable = false;
  bool invert_yaw = false;
  std::string serial_port;
  int serial_baud = 115200;
  std::uint16_t v3_state_timeout_ms = 50;
  std::uint16_t v3_aim_grace_timeout_ms = 40;
  double v3_aim_slew_pitch_dps = 0.0;
  double v3_aim_slew_yaw_dps = 0.0;
  double v3_aim_pitch_min_deg = -16.0;
  double v3_aim_pitch_max_deg = 19.0;
  double fixed_bullet_speed_m_s = 27.0;
  std::string enemy_color = "blue";
  LatencyPlotConfig latency_viz;
};

class V3RuntimePolicy
{
public:
  V3RuntimePolicy(bool v3_control_enable, std::uint16_t state_timeout_ms);

  bool control_enable(bool requested) const;
  std::optional<io::GimbalV3Pose> frame_pose(
    const io::GimbalV3LiteRuntimeLink & link,
    std::uint32_t frame_vision_time_us) const;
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
  std::unique_ptr<io::GimbalV3LiteRuntimeLink> gimbal_v3_;
  V3RuntimePolicy v3_policy_;
  vision::YoloDetector detector_;
  tracking::AutoAimBridge bridge_;
  V3TrackingSession v3_tracking_session_;
  tracking::FireController fire_controller_;
  std::unique_ptr<V3CommandPublisher> v3_publisher_;
  FrameTraceWriter trace_writer_;
  SessionRecorder session_recorder_;
  LatencyPlot latency_plot_;
  DetectionBroadcaster detection_broadcaster_;

  std::uint64_t frame_index_ = 0;
  FrameProfiler profiler_;

  RuntimeConfig load_config(const std::string & config_path) const;
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__RUNTIME_HPP
