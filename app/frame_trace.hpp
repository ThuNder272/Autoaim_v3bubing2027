#ifndef SF2_CPP__APP__FRAME_TRACE_HPP
#define SF2_CPP__APP__FRAME_TRACE_HPP

#include <array>
#include <cstdint>
#include <fstream>
#include <iosfwd>
#include <opencv2/core.hpp>
#include <string>
#include <chrono>
#include <vector>

#include "app/debug_frame_state.hpp"
#include "protocol/armor_packet.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "vision/detection_types.hpp"

namespace sf2
{
namespace io {struct GimbalV3LinkCounters;}
namespace app
{

struct FrameTrace
{
  std::uint64_t frame_id = 0;
  double timestamp_s = 0.0;
  int frame_width = 0;
  int frame_height = 0;

  int detection_count = 0;
  bool detection_present = false;
  float detection_confidence = 0.0F;
  float quad_confidence = 0.0F;
  std::string detection_label;
  int bbox_x = 0;
  int bbox_y = 0;
  int bbox_w = 0;
  int bbox_h = 0;

  bool has_corners = false;
  std::array<cv::Point2f, 4> corners {};

  std::string status;
  std::string source;
  std::string tracker_state;
  int tracked_target_count = 0;
  int tracker_confirmed_armor_id = -1;
  double tracker_selected_area_ratio = 0.0;
  double tracker_selected_score = 1e10;
  bool tracker_keep_last_id = false;
  bool spin_mode = false;
  double target_angular_speed_rad_s = 0.0;
  // 清单 6.5:关联/NIS 透传字段(填充见 FrameTrace::build;CSV 列在末尾追加)。
  // score 关联模式下 assoc_d2/assoc_gate_pass 恒为 0/false;n_updated_armors 语义
  // 见 Tracker::DebugSelectionInfo;nis 为目标 EKF 最近一次 update 的 data["nis"]。
  double assoc_d2 = 0.0;
  bool assoc_gate_pass = false;
  int n_updated_armors = 0;
  double nis = 0.0;
  // yaw 连续性监测指标(YawContinuityMonitor 滚动 2s 窗口);样本不足时 -1
  double yaw_rate_smooth_dps = -1.0;
  double yaw_stall_pct = -1.0;
  double yaw_stop_rate = -1.0;
  double yaw_cmd_on_pct = -1.0;
  double yaw_exec_mismatch_pct = -1.0;
  bool aim_valid = false;
  std::string aim_source = "none";
  std::string aim_block_reason = "no_target";
  int aim_selected_armor_id = -1;
  int aim_command_armor_id = -1;
  double aim_center_delta_px = -1.0;
  int aim_center_x = 0;
  int aim_center_y = 0;
  bool preview_available = false;
  std::string preview_source = "none";
  int preview_selected_armor_id = -1;
  double preview_center_delta_px = -1.0;
  double preview_reuse_age_ms = -1.0;
  double preview_dt_ms = 0.0;
  int preview_center_x = 0;
  int preview_center_y = 0;
  std::string pose_source = "none";
  std::string pose_lookup_mode = "none";
  double pose_query_age_ms = -1.0;
  double pose_feedback_age_ms = -1.0;
  double pose_query_time_offset_ms = 0.0;
  bool pose_has_quaternion = false;
  double pose_yaw_deg = 0.0;
  double pose_pitch_deg = 0.0;
  std::string target_type;
  double distance_m = 0.0;
  // 弹道超抬高角(上正,rad);CSV 列按惯例追加在行尾(见 append_uart_trace_row 之后)
  double aim_pitch_drop_rad = 0.0;
  std::string pnp_source = "none";
  double pnp_reprojection_error = -1.0;
  bool pnp_valid = false;
  bool pnp_used_bbox_fallback = false;
  std::string fire_state = "IDLE";
  std::string fire_block_reason = "disabled";
  bool fire_enabled = false;
  double fire_yaw_error_deg = 0.0;
  double fire_pitch_error_deg = 0.0;
  int fire_stable_count = 0;
  bool ec_feedback_fresh = false;
  bool feedback_valid = false;
  int feedback_mode = 0;
  bool feedback_shoot = false;
  double feedback_yaw_deg = 0.0;
  double feedback_pitch_deg = 0.0;
  double feedback_yaw_rate_dps = 0.0;
  double feedback_pitch_rate_dps = 0.0;
  bool uart_open = false;
  bool uart_legacy_fresh = false;
  bool uart_echo_fresh = false;
  bool uart_pose_fresh = false;
  std::uint64_t uart_tx_ok = 0;
  std::uint64_t uart_tx_simulated = 0;
  std::uint64_t uart_tx_dropped_closed = 0;
  std::uint64_t uart_tx_short = 0;
  std::uint64_t uart_rx_bytes = 0;
  std::uint64_t uart_legacy_ok = 0;
  std::uint64_t uart_legacy_invalid = 0;
  std::uint64_t uart_echo_ok = 0;
  std::uint64_t uart_echo_invalid = 0;
  std::uint64_t uart_echo_duplicate = 0;
  std::uint64_t uart_echo_out_of_window = 0;
  std::uint64_t uart_noise_bytes = 0;
  std::uint64_t uart_buffered_bytes = 0;
  std::uint64_t uart_read_errors = 0;
  std::uint64_t uart_read_available_errors = 0;
  std::uint64_t uart_read_data_errors = 0;
  std::uint64_t uart_write_errors = 0;
  std::uint64_t uart_open_errors = 0;
  std::string uart_last_error;
  double transport_latency_ms = -1.0;
  double bullet_speed_mps = 0.0;
  double fps_estimate = 0.0;
  double detector_total_ms = 0.0;
  double detector_pre_ms = 0.0;
  double detector_forward_ms = 0.0;
  double detector_post_ms = 0.0;
  double track_ms = 0.0;
  double uart_send_ms = 0.0;
  double draw_ms = 0.0;
  double loop_ms = 0.0;
  // L1 实测:图像时间戳 → 本帧 trace 构造(即命令已发出)的墙钟延迟,ms。
  // 这是 catch_up_horizon_s 想补偿的量,也是第 0 步量化的核心指标。
  double pipeline_latency_ms = -1.0;

  bool packet_has_target = false;
  bool packet_fire = false;
  double packet_yaw_deg = 0.0;
  double packet_pitch_deg = 0.0;
  int packet_armor_x = 0;
  int packet_armor_y = 0;

  bool v3_event_new = false;
  std::uint64_t v3_transaction_sequence = 0;
  std::uint64_t v3_dropped_events_total = 0;
  int v3_send_status = -1;
  bool v3_reference_sent = false;
  bool v3_control_enable = false;
  bool v3_fire_request = false;
  bool v3_target_valid = false;
  bool v3_pitch_evidence_valid = false;
  double v3_aim_planar_range_m = 0.0;
  double v3_aim_world_z_m = 0.0;
  double v3_aim_ballistic_pitch_down_rad = 0.0;
  double v3_pose_epoch = 0.0;
  double v3_reference_time_ec_us = 0.0;
  double v3_command_sequence = 0.0;
  double v3_yaw_ref_rad = 0.0;
  double v3_pitch_ref_rad = 0.0;
  double v3_yaw_rate_ref_rad_s = 0.0;
  double v3_pitch_rate_ref_rad_s = 0.0;
  bool v3_velocity_valid = false;
  bool v3_acceleration_valid = false;
  double v3_yaw_acc_ref_rad_s2 = 0.0;
  double v3_pitch_acc_ref_rad_s2 = 0.0;
  double v3_yaw_actual_rad = 0.0;
  double v3_pitch_actual_rad = 0.0;
  double v3_yaw_rate_actual_rad_s = 0.0;
  double v3_pitch_rate_actual_rad_s = 0.0;
  double v3_yaw_error_rad = 0.0;
  double v3_pitch_error_rad = 0.0;
  double v3_yaw_output_permille = 0.0;
  double v3_pitch_output_permille = 0.0;
  std::uint16_t v3_command_age_ms = 0;
  std::uint16_t v3_status_flags = 0;
  bool v3_state_sample_valid = false;
  std::uint16_t v3_state_sequence = 0;
  double v3_state_time_s = 0.0;
  std::uint16_t v3_state_pose_epoch = 0;
  double v3_state_qw = 0.0;
  double v3_state_qx = 0.0;
  double v3_state_qy = 0.0;
  double v3_state_qz = 0.0;
  double v3_state_raw_q_norm = 0.0;
  bool v3_telemetry_valid = false;
  std::uint16_t v3_telemetry_sequence = 0;
  double v3_telemetry_time_s = 0.0;
  std::uint16_t v3_control_loop_dt_us = 0;
  std::uint16_t v3_control_loop_dt_max_us = 0;
  std::uint16_t v3_yaw_saturation_count = 0;
  std::uint16_t v3_pitch_saturation_count = 0;
  double v3_yaw_position_error_rad = 0.0;
  double v3_pitch_position_error_rad = 0.0;
  double v3_yaw_rate_error_rad_s = 0.0;
  double v3_pitch_rate_error_rad_s = 0.0;
  std::uint16_t v3_rx_crc_error_count = 0;
  std::uint16_t v3_rx_drop_count = 0;
  std::uint64_t v3_link_crc_errors_total = 0;
  std::uint64_t v3_link_invalid_quaternion_frames_total = 0;
  std::uint64_t v3_link_duplicate_state_frames_total = 0;
  std::uint64_t v3_link_reordered_state_frames_total = 0;
  std::uint64_t v3_link_decode_invalid_state_frames_total = 0;
  std::uint64_t v3_link_post_lock_unsynced_state_frames_total = 0;
  std::uint64_t v3_link_unsafe_rejected_state_frames_total = 0;
  std::uint64_t v3_link_state_frames_total = 0;
  std::uint64_t v3_link_telemetry_frames_total = 0;
  double v3_clock_offset_us = 0.0;
  double v3_clock_rtt_us = 0.0;
  bool v3_clock_sync_valid = false;
  bool v3_trace_complete = false;

  static FrameTrace build(
    const cv::Size & frame_size,
    std::chrono::steady_clock::time_point timestamp,
    const std::vector<vision::Detection2D> & detections,
    const protocol::AimPacketCommand & packet_command,
    const tracking::TrackResult & track_result,
    const DebugFrameState & debug_state);

  static std::vector<std::string> uart_trace_column_names();
  static void append_uart_trace_header(std::ostream & out);
  static void append_uart_trace_row(std::ostream & out, const FrameTrace & trace);
};

class FrameTraceWriter
{
public:
  explicit FrameTraceWriter(const std::string & config_path);

  bool enabled() const;
  const std::string & output_path() const;
  void write(const FrameTrace & trace);
  void write_completion_marker(const io::GimbalV3LinkCounters & final_counters);
  void flush();

private:
  bool enabled_ = false;
  int flush_interval_ = 30;
  int pending_writes_ = 0;
  std::string output_path_;
  std::ofstream stream_;

  static std::string resolve_path(const std::string & config_path, const std::string & raw_path);
  void write_header();
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__FRAME_TRACE_HPP
