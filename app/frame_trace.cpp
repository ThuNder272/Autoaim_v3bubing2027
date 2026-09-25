#include "app/frame_trace.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "app/debug_frame_state.hpp"
#include "io/gimbal_v3_link.hpp"
#include "protocol/armor_packet.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "vision/detection_types.hpp"

namespace sf2
{
namespace app
{
namespace
{

constexpr std::array<const char *, 24> kUartTraceColumnNames = {
  "uart_open",
  "uart_legacy_fresh",
  "uart_echo_fresh",
  "uart_pose_fresh",
  "uart_tx_ok",
  "uart_tx_simulated",
  "uart_tx_dropped_closed",
  "uart_tx_short",
  "uart_rx_bytes",
  "uart_legacy_ok",
  "uart_legacy_invalid",
  "uart_echo_ok",
  "uart_echo_invalid",
  "uart_duplicate_latency_echoes",
  "uart_out_of_window_latency_echoes",
  "uart_noise_bytes",
  "uart_buffered_bytes",
  "uart_read_errors",
  "uart_read_available_errors",
  "uart_read_data_errors",
  "uart_write_errors",
  "uart_open_errors",
  "transport_latency_ms",
  "uart_last_error",
};

std::string csv_escape(const std::string & value)
{
  std::string escaped;
  escaped.reserve(value.size() + 2);
  escaped.push_back('"');
  for (const char ch : value) {
    if (ch == '"') {
      escaped.push_back('"');
    }
    escaped.push_back(ch);
  }
  escaped.push_back('"');
  return escaped;
}

}  // namespace

FrameTraceWriter::FrameTraceWriter(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  enabled_ = yaml["trace"]["enabled"] ? yaml["trace"]["enabled"].as<bool>() : false;
  flush_interval_ = yaml["trace"]["flush_interval"] ? yaml["trace"]["flush_interval"].as<int>() : 30;
  output_path_ = yaml["trace"]["output_path"]
                   ? resolve_path(config_path, yaml["trace"]["output_path"].as<std::string>())
                   : "";
  if (!enabled_ || output_path_.empty()) {
    enabled_ = false;
    return;
  }

  try {
    const auto path = std::filesystem::path(output_path_);
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }
    stream_.open(output_path_, std::ios::out | std::ios::trunc);
    if (!stream_.is_open()) {
      enabled_ = false;
      std::cerr << "[trace] failed to open " << output_path_ << std::endl;
      return;
    }
    write_header();
    std::cout << "[trace] writing frame trace to " << output_path_ << std::endl;
  } catch (const std::exception & e) {
    enabled_ = false;
    std::cerr << "[trace] failed to initialize trace output: " << e.what() << std::endl;
  }
}

bool FrameTraceWriter::enabled() const
{
  return enabled_ && stream_.is_open();
}

const std::string & FrameTraceWriter::output_path() const
{
  return output_path_;
}

void FrameTraceWriter::write(const FrameTrace & trace)
{
  if (!enabled()) {
    return;
  }

  stream_
    << trace.frame_id << ','
    << std::fixed << std::setprecision(6) << trace.timestamp_s << ','
    << trace.frame_width << ','
    << trace.frame_height << ','
    << trace.detection_count << ','
    << trace.detection_present << ','
    << trace.detection_confidence << ','
    << trace.quad_confidence << ','
    << csv_escape(trace.detection_label) << ','
    << trace.bbox_x << ','
    << trace.bbox_y << ','
    << trace.bbox_w << ','
    << trace.bbox_h << ','
    << trace.has_corners << ','
    << trace.corners[0].x << ',' << trace.corners[0].y << ','
    << trace.corners[1].x << ',' << trace.corners[1].y << ','
    << trace.corners[2].x << ',' << trace.corners[2].y << ','
    << trace.corners[3].x << ',' << trace.corners[3].y << ','
    << csv_escape(trace.status) << ','
    << csv_escape(trace.source) << ','
    << csv_escape(trace.tracker_state) << ','
    << trace.tracked_target_count << ','
    << trace.tracker_confirmed_armor_id << ','
    << trace.tracker_selected_area_ratio << ','
    << trace.tracker_selected_score << ','
    << trace.tracker_keep_last_id << ','
    << trace.spin_mode << ','
    << trace.target_angular_speed_rad_s << ','
    << trace.aim_valid << ','
    << csv_escape(trace.aim_source) << ','
    << csv_escape(trace.aim_block_reason) << ','
    << trace.aim_selected_armor_id << ','
    << trace.aim_command_armor_id << ','
    << trace.aim_center_delta_px << ','
    << trace.aim_center_x << ','
    << trace.aim_center_y << ','
    << trace.preview_available << ','
    << csv_escape(trace.preview_source) << ','
    << trace.preview_selected_armor_id << ','
    << trace.preview_center_delta_px << ','
    << trace.preview_reuse_age_ms << ','
    << trace.preview_dt_ms << ','
    << trace.preview_center_x << ','
    << trace.preview_center_y << ','
    << csv_escape(trace.pose_source) << ','
    << csv_escape(trace.pose_lookup_mode) << ','
    << trace.pose_query_age_ms << ','
    << trace.pose_feedback_age_ms << ','
    << trace.pose_query_time_offset_ms << ','
    << trace.pose_has_quaternion << ','
    << trace.pose_yaw_deg << ','
    << trace.pose_pitch_deg << ','
    << csv_escape(trace.target_type) << ','
    << trace.distance_m << ','
    << csv_escape(trace.pnp_source) << ','
    << trace.pnp_reprojection_error << ','
    << trace.pnp_valid << ','
    << trace.pnp_used_bbox_fallback << ','
    << csv_escape(trace.fire_state) << ','
    << csv_escape(trace.fire_block_reason) << ','
    << trace.fire_enabled << ','
    << trace.fire_yaw_error_deg << ','
    << trace.fire_pitch_error_deg << ','
    << trace.fire_stable_count << ','
    << trace.ec_feedback_fresh << ','
    << trace.feedback_valid << ','
    << trace.feedback_mode << ','
    << trace.feedback_shoot << ','
    << trace.feedback_yaw_deg << ','
    << trace.feedback_pitch_deg << ','
    << trace.feedback_yaw_rate_dps << ','
    << trace.feedback_pitch_rate_dps << ',';
  FrameTrace::append_uart_trace_row(stream_, trace);
  stream_
    << trace.bullet_speed_mps << ','
    << trace.fps_estimate << ','
    << trace.detector_total_ms << ','
    << trace.detector_pre_ms << ','
    << trace.detector_forward_ms << ','
    << trace.detector_post_ms << ','
    << trace.track_ms << ','
    << trace.uart_send_ms << ','
    << trace.draw_ms << ','
    << trace.loop_ms << ','
    << std::setprecision(3) << trace.pipeline_latency_ms << ','
    << std::setprecision(6)
    << trace.packet_has_target << ','
    << trace.packet_fire << ','
    << trace.packet_yaw_deg << ','
    << trace.packet_pitch_deg << ','
    << trace.packet_armor_x << ','
    << trace.packet_armor_y << ','
    << trace.assoc_d2 << ','
    << trace.assoc_gate_pass << ','
    << trace.n_updated_armors << ','
    << trace.nis << ','
    << std::setprecision(3) << trace.yaw_rate_smooth_dps << ','
    << trace.yaw_stall_pct << ','
    << trace.yaw_stop_rate << ','
    << trace.yaw_cmd_on_pct << ','
    << trace.yaw_exec_mismatch_pct << ','
    << std::setprecision(6) << trace.aim_pitch_drop_rad << ','
    << trace.v3_event_new << ','
    << trace.v3_transaction_sequence << ','
    << trace.v3_dropped_events_total << ','
    << trace.v3_send_status << ','
    << trace.v3_reference_sent << ','
    << trace.v3_control_enable << ','
    << trace.v3_fire_request << ','
    << trace.v3_pose_epoch << ','
    << trace.v3_reference_time_ec_us << ','
    << trace.v3_command_sequence << ','
    << trace.v3_yaw_ref_rad << ','
    << trace.v3_pitch_ref_rad << ','
    << trace.v3_yaw_rate_ref_rad_s << ','
    << trace.v3_pitch_rate_ref_rad_s << ','
    << trace.v3_velocity_valid << ','
    << trace.v3_acceleration_valid << ','
    << trace.v3_yaw_acc_ref_rad_s2 << ','
    << trace.v3_pitch_acc_ref_rad_s2 << ','
    << trace.v3_yaw_actual_rad << ','
    << trace.v3_pitch_actual_rad << ','
    << trace.v3_yaw_rate_actual_rad_s << ','
    << trace.v3_pitch_rate_actual_rad_s << ','
    << trace.v3_yaw_error_rad << ','
    << trace.v3_pitch_error_rad << ','
    << trace.v3_yaw_output_permille << ','
    << trace.v3_pitch_output_permille << ','
    << trace.v3_command_age_ms << ','
    << trace.v3_status_flags << ','
    << trace.v3_state_sample_valid << ','
    << trace.v3_state_sequence << ','
    << trace.v3_state_time_s << ','
    << trace.v3_state_pose_epoch << ','
    << trace.v3_state_qw << ','
    << trace.v3_state_qx << ','
    << trace.v3_state_qy << ','
    << trace.v3_state_qz << ','
    << trace.v3_state_raw_q_norm << ','
    << trace.v3_telemetry_valid << ','
    << trace.v3_telemetry_sequence << ','
    << trace.v3_telemetry_time_s << ','
    << trace.v3_control_loop_dt_us << ','
    << trace.v3_control_loop_dt_max_us << ','
    << trace.v3_yaw_saturation_count << ','
    << trace.v3_pitch_saturation_count << ','
    << trace.v3_yaw_position_error_rad << ','
    << trace.v3_pitch_position_error_rad << ','
    << trace.v3_yaw_rate_error_rad_s << ','
    << trace.v3_pitch_rate_error_rad_s << ','
    << trace.v3_rx_crc_error_count << ','
    << trace.v3_rx_drop_count << ','
    << trace.v3_link_crc_errors_total << ','
    << trace.v3_link_invalid_quaternion_frames_total << ','
    << trace.v3_link_duplicate_state_frames_total << ','
    << trace.v3_link_reordered_state_frames_total << ','
    << trace.v3_link_decode_invalid_state_frames_total << ','
    << trace.v3_link_post_lock_unsynced_state_frames_total << ','
    << trace.v3_link_unsafe_rejected_state_frames_total << ','
    << trace.v3_link_state_frames_total << ','
    << trace.v3_link_telemetry_frames_total << ','
    << trace.v3_clock_offset_us << ','
    << trace.v3_clock_rtt_us << ','
    << trace.v3_clock_sync_valid << ','
    << trace.v3_target_valid << ','
    << trace.v3_pitch_evidence_valid << ','
    << trace.v3_aim_planar_range_m << ','
    << trace.v3_aim_world_z_m << ','
    << trace.v3_aim_ballistic_pitch_down_rad << ','
    << trace.v3_trace_complete
    << '\n';

  ++pending_writes_;
  if (pending_writes_ >= std::max(1, flush_interval_)) {
    flush();
  }
}

void FrameTraceWriter::write_completion_marker(
  const io::GimbalV3LinkCounters & final_counters)
{
  if (!enabled()) {
    return;
  }
  FrameTrace marker;
  marker.status = "SHUTDOWN_COMPLETE";
  marker.v3_trace_complete = true;
  marker.v3_link_crc_errors_total = final_counters.parser_crc_errors;
  marker.v3_link_invalid_quaternion_frames_total = final_counters.invalid_quaternion_frames;
  marker.v3_link_duplicate_state_frames_total = final_counters.duplicate_state_frames;
  marker.v3_link_reordered_state_frames_total = final_counters.reordered_state_frames;
  marker.v3_link_decode_invalid_state_frames_total =
    final_counters.decode_invalid_state_frames;
  marker.v3_link_post_lock_unsynced_state_frames_total =
    final_counters.post_lock_unsynced_state_frames;
  marker.v3_link_unsafe_rejected_state_frames_total =
    final_counters.unsafe_rejected_state_frames;
  marker.v3_link_state_frames_total = final_counters.state_frames;
  marker.v3_link_telemetry_frames_total = final_counters.telemetry_frames;
  write(marker);
  flush();
}

void FrameTraceWriter::flush()
{
  if (!enabled()) {
    return;
  }
  stream_.flush();
  pending_writes_ = 0;
}

std::string FrameTraceWriter::resolve_path(const std::string & config_path, const std::string & raw_path)
{
  if (raw_path.empty()) {
    return raw_path;
  }
  const auto path = std::filesystem::path(raw_path);
  if (path.is_absolute()) {
    return path.string();
  }
  return (std::filesystem::path(config_path).parent_path() / path).lexically_normal().string();
}

void FrameTraceWriter::write_header()
{
  stream_
    << "frame_id,timestamp_s,frame_width,frame_height,detection_count,detection_present,"
    << "detection_confidence,quad_confidence,detection_label,bbox_x,bbox_y,bbox_w,bbox_h,"
    << "has_corners,corner0_x,corner0_y,corner1_x,corner1_y,corner2_x,corner2_y,corner3_x,corner3_y,"
    << "status,source,tracker_state,tracked_target_count,tracker_confirmed_armor_id,tracker_selected_area_ratio,tracker_selected_score,tracker_keep_last_id,spin_mode,target_angular_speed_rad_s,aim_valid,aim_source,aim_block_reason,aim_selected_armor_id,aim_command_armor_id,aim_center_delta_px,aim_center_x,aim_center_y,preview_available,preview_source,preview_selected_armor_id,preview_center_delta_px,preview_reuse_age_ms,preview_dt_ms,preview_center_x,preview_center_y,pose_source,pose_lookup_mode,pose_query_age_ms,pose_feedback_age_ms,pose_query_time_offset_ms,pose_has_quaternion,pose_yaw_deg,pose_pitch_deg,target_type,distance_m,"
    << "pnp_source,pnp_reprojection_error,pnp_valid,pnp_used_bbox_fallback,"
    << "fire_state,fire_block_reason,fire_enabled,fire_yaw_error_deg,fire_pitch_error_deg,fire_stable_count,"
    << "ec_feedback_fresh,feedback_valid,feedback_mode,feedback_shoot,feedback_yaw_deg,"
    << "feedback_pitch_deg,feedback_yaw_rate_dps,feedback_pitch_rate_dps,";
  FrameTrace::append_uart_trace_header(stream_);
  stream_
    << "bullet_speed_mps,"
    << "fps_estimate,detector_total_ms,detector_pre_ms,detector_forward_ms,detector_post_ms,track_ms,"
    << "uart_send_ms,draw_ms,loop_ms,pipeline_latency_ms,"
    << "packet_has_target,packet_fire,packet_yaw_deg,packet_pitch_deg,"
    << "packet_armor_x,packet_armor_y,"
    << "assoc_d2,assoc_gate_pass,n_updated_armors,nis,"
    << "yaw_rate_smooth_dps,yaw_stall_pct,yaw_stop_rate,yaw_cmd_on_pct,yaw_exec_mismatch_pct,"
    << "aim_pitch_drop_rad,"
    << "v3_event_new,v3_transaction_sequence,v3_dropped_events_total,"
    << "v3_send_status,v3_reference_sent,v3_control_enable,v3_fire_request,"
    << "v3_pose_epoch,v3_reference_time_ec_us,v3_command_sequence,"
    << "v3_yaw_ref_rad,v3_pitch_ref_rad,v3_yaw_rate_ref_rad_s,v3_pitch_rate_ref_rad_s,"
    << "v3_velocity_valid,v3_acceleration_valid,"
    << "v3_yaw_acc_ref_rad_s2,v3_pitch_acc_ref_rad_s2,"
    << "v3_yaw_actual_rad,v3_pitch_actual_rad,v3_yaw_rate_actual_rad_s,"
    << "v3_pitch_rate_actual_rad_s,v3_yaw_error_rad,v3_pitch_error_rad,"
    << "v3_yaw_output_permille,v3_pitch_output_permille,v3_command_age_ms,"
    << "v3_status_flags,v3_state_sample_valid,v3_state_sequence,v3_state_time_s,"
    << "v3_state_pose_epoch,v3_state_qw,v3_state_qx,v3_state_qy,v3_state_qz,"
    << "v3_state_raw_q_norm,"
    << "v3_telemetry_valid,v3_telemetry_sequence,v3_telemetry_time_s,"
    << "v3_control_loop_dt_us,v3_control_loop_dt_max_us,"
    << "v3_yaw_saturation_count,v3_pitch_saturation_count,"
    << "v3_yaw_position_error_rad,v3_pitch_position_error_rad,"
    << "v3_yaw_rate_error_rad_s,v3_pitch_rate_error_rad_s,"
    << "v3_rx_crc_error_count,v3_rx_drop_count,"
    << "v3_link_crc_errors_total,v3_link_invalid_quaternion_frames_total,"
    << "v3_link_duplicate_state_frames_total,v3_link_reordered_state_frames_total,"
    << "v3_link_decode_invalid_state_frames_total,"
    << "v3_link_post_lock_unsynced_state_frames_total,"
    << "v3_link_unsafe_rejected_state_frames_total,"
    << "v3_link_state_frames_total,v3_link_telemetry_frames_total,"
    << "v3_clock_offset_us,v3_clock_rtt_us,v3_clock_sync_valid,"
    << "v3_target_valid,v3_pitch_evidence_valid,v3_aim_planar_range_m,"
    << "v3_aim_world_z_m,v3_aim_ballistic_pitch_down_rad,v3_trace_complete\n";
}

FrameTrace FrameTrace::build(
  const cv::Size & frame_size,
  std::chrono::steady_clock::time_point timestamp,
  const std::vector<vision::Detection2D> & detections,
  const protocol::AimPacketCommand & packet_command,
  const tracking::TrackResult & track_result,
  const DebugFrameState & debug_state)
{
  FrameTrace trace;
  trace.frame_id = debug_state.frame_id;
  trace.timestamp_s = std::chrono::duration<double>(timestamp.time_since_epoch()).count();
  trace.pipeline_latency_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - timestamp)
      .count();
  trace.frame_width = frame_size.width;
  trace.frame_height = frame_size.height;
  trace.detection_count = static_cast<int>(detections.size());
  trace.status = debug_state.status;
  trace.source = debug_state.source;
  trace.tracker_state = debug_state.tracker_state;
  trace.tracked_target_count = debug_state.tracked_target_count;
  trace.tracker_confirmed_armor_id = debug_state.tracker_confirmed_armor_id;
  trace.tracker_selected_area_ratio = debug_state.tracker_selected_area_ratio;
  trace.tracker_selected_score = debug_state.tracker_selected_score;
  trace.tracker_keep_last_id = debug_state.tracker_keep_last_id;
  trace.spin_mode = debug_state.spin_mode;
  trace.target_angular_speed_rad_s = debug_state.target_angular_speed_rad_s;
  trace.aim_valid = debug_state.aim_valid;
  trace.aim_source = debug_state.aim_source;
  trace.aim_block_reason = debug_state.aim_block_reason;
  trace.aim_selected_armor_id = debug_state.aim_selected_armor_id;
  trace.aim_command_armor_id = debug_state.aim_command_armor_id;
  trace.aim_center_delta_px = debug_state.aim_center_delta_px;
  trace.aim_center_x = track_result.aim_center.x;
  trace.aim_center_y = track_result.aim_center.y;
  trace.preview_available = debug_state.preview_available;
  trace.preview_source = debug_state.preview_source;
  trace.preview_selected_armor_id = debug_state.preview_selected_armor_id;
  trace.preview_center_delta_px = debug_state.preview_center_delta_px;
  trace.preview_reuse_age_ms = debug_state.preview_reuse_age_ms;
  trace.preview_dt_ms = debug_state.preview_dt_ms;
  trace.preview_center_x = track_result.preview_center.x;
  trace.preview_center_y = track_result.preview_center.y;
  trace.pose_source = debug_state.pose_source;
  trace.pose_lookup_mode = debug_state.pose_lookup_mode;
  trace.pose_query_age_ms = debug_state.pose_query_age_ms;
  trace.pose_feedback_age_ms = debug_state.pose_feedback_age_ms;
  trace.pose_query_time_offset_ms = debug_state.pose_query_time_offset_ms;
  trace.pose_has_quaternion = debug_state.pose_has_quaternion;
  trace.pose_yaw_deg = debug_state.pose_yaw_deg;
  trace.pose_pitch_deg = debug_state.pose_pitch_deg;
  trace.detection_present = !detections.empty();
  trace.ec_feedback_fresh = debug_state.ec_feedback_fresh;
  trace.feedback_valid = debug_state.feedback_valid;
  trace.feedback_mode = static_cast<int>(debug_state.feedback_mode);
  trace.feedback_shoot = debug_state.feedback_shoot;
  trace.feedback_yaw_deg = debug_state.feedback_yaw_deg;
  trace.feedback_pitch_deg = debug_state.feedback_pitch_deg;
  trace.feedback_yaw_rate_dps = debug_state.feedback_yaw_rate_dps;
  trace.feedback_pitch_rate_dps = debug_state.feedback_pitch_rate_dps;
  trace.uart_open = debug_state.uart_open;
  trace.uart_legacy_fresh = debug_state.uart_legacy_fresh;
  trace.uart_echo_fresh = debug_state.uart_echo_fresh;
  trace.uart_pose_fresh = debug_state.uart_pose_fresh;
  trace.uart_tx_ok = debug_state.uart_tx_ok;
  trace.uart_tx_simulated = debug_state.uart_tx_simulated;
  trace.uart_tx_dropped_closed = debug_state.uart_tx_dropped_closed;
  trace.uart_tx_short = debug_state.uart_tx_short;
  trace.uart_rx_bytes = debug_state.uart_rx_bytes;
  trace.uart_legacy_ok = debug_state.uart_legacy_ok;
  trace.uart_legacy_invalid = debug_state.uart_legacy_invalid;
  trace.uart_echo_ok = debug_state.uart_echo_ok;
  trace.uart_echo_invalid = debug_state.uart_echo_invalid;
  trace.uart_echo_duplicate = debug_state.uart_echo_duplicate;
  trace.uart_echo_out_of_window = debug_state.uart_echo_out_of_window;
  trace.uart_noise_bytes = debug_state.uart_noise_bytes;
  trace.uart_buffered_bytes = debug_state.uart_buffered_bytes;
  trace.uart_read_errors = debug_state.uart_read_errors;
  trace.uart_read_available_errors = debug_state.uart_read_available_errors;
  trace.uart_read_data_errors = debug_state.uart_read_data_errors;
  trace.uart_write_errors = debug_state.uart_write_errors;
  trace.uart_open_errors = debug_state.uart_open_errors;
  trace.transport_latency_ms = debug_state.transport_latency_ms;
  trace.uart_last_error = debug_state.uart_last_error;
  trace.bullet_speed_mps = debug_state.bullet_speed_mps;
  trace.fps_estimate = debug_state.fps_estimate;
  trace.detector_total_ms = debug_state.detector_total_ms;
  trace.detector_pre_ms = debug_state.detector_pre_ms;
  trace.detector_forward_ms = debug_state.detector_forward_ms;
  trace.detector_post_ms = debug_state.detector_post_ms;
  trace.track_ms = debug_state.track_ms;
  trace.uart_send_ms = debug_state.uart_send_ms;
  trace.draw_ms = debug_state.draw_ms;
  trace.loop_ms = debug_state.loop_ms;
  trace.distance_m = debug_state.aim_distance_m;
  trace.aim_pitch_drop_rad = debug_state.aim_pitch_drop_rad;
  trace.pnp_source = debug_state.pnp_source;
  trace.fire_state = debug_state.fire_state;
  trace.fire_block_reason = debug_state.fire_block_reason;
  trace.fire_enabled = debug_state.fire_enabled;
  trace.fire_yaw_error_deg = debug_state.fire_yaw_error_deg;
  trace.fire_pitch_error_deg = debug_state.fire_pitch_error_deg;
  trace.fire_stable_count = debug_state.fire_stable_count;
  trace.packet_has_target = packet_command.has_target;
  trace.packet_fire = packet_command.fire;
  trace.packet_yaw_deg = packet_command.yaw_deg;
  trace.packet_pitch_deg = packet_command.pitch_deg;
  trace.packet_armor_x = packet_command.armor_x;
  trace.packet_armor_y = packet_command.armor_y;
  trace.assoc_d2 = track_result.assoc_d2;
  trace.assoc_gate_pass = track_result.assoc_gate_pass;
  trace.n_updated_armors = track_result.n_updated_armors;
  trace.nis = track_result.last_update_nis;
  trace.yaw_rate_smooth_dps = debug_state.yaw_rate_smooth_dps;
  trace.yaw_stall_pct = debug_state.yaw_stall_pct;
  trace.yaw_stop_rate = debug_state.yaw_stop_rate;
  trace.yaw_cmd_on_pct = debug_state.yaw_cmd_on_pct;
  trace.yaw_exec_mismatch_pct = debug_state.yaw_exec_mismatch_pct;
  trace.v3_event_new = debug_state.v3_event_new;
  trace.v3_transaction_sequence = debug_state.v3_transaction_sequence;
  trace.v3_dropped_events_total = debug_state.v3_dropped_events_total;
  trace.v3_send_status = debug_state.v3_send_status;
  trace.v3_reference_sent = debug_state.v3_reference_sent;
  trace.v3_control_enable = debug_state.v3_control_enable;
  trace.v3_fire_request = debug_state.v3_fire_request;
  trace.v3_target_valid = debug_state.v3_target_valid;
  trace.v3_pitch_evidence_valid = debug_state.v3_pitch_evidence_valid;
  trace.v3_aim_planar_range_m = debug_state.v3_aim_planar_range_m;
  trace.v3_aim_world_z_m = debug_state.v3_aim_world_z_m;
  trace.v3_aim_ballistic_pitch_down_rad = debug_state.v3_aim_ballistic_pitch_down_rad;
  trace.v3_pose_epoch = debug_state.v3_pose_epoch;
  trace.v3_reference_time_ec_us = debug_state.v3_reference_time_ec_us;
  trace.v3_command_sequence = debug_state.v3_command_sequence;
  trace.v3_yaw_ref_rad = debug_state.v3_yaw_ref_rad;
  trace.v3_pitch_ref_rad = debug_state.v3_pitch_ref_rad;
  trace.v3_yaw_rate_ref_rad_s = debug_state.v3_yaw_rate_ref_rad_s;
  trace.v3_pitch_rate_ref_rad_s = debug_state.v3_pitch_rate_ref_rad_s;
  trace.v3_velocity_valid = debug_state.v3_velocity_valid;
  trace.v3_acceleration_valid = debug_state.v3_acceleration_valid;
  trace.v3_yaw_acc_ref_rad_s2 = debug_state.v3_yaw_acc_ref_rad_s2;
  trace.v3_pitch_acc_ref_rad_s2 = debug_state.v3_pitch_acc_ref_rad_s2;
  trace.v3_yaw_actual_rad = debug_state.v3_yaw_actual_rad;
  trace.v3_pitch_actual_rad = debug_state.v3_pitch_actual_rad;
  trace.v3_yaw_rate_actual_rad_s = debug_state.v3_yaw_rate_actual_rad_s;
  trace.v3_pitch_rate_actual_rad_s = debug_state.v3_pitch_rate_actual_rad_s;
  trace.v3_yaw_error_rad = debug_state.v3_yaw_error_rad;
  trace.v3_pitch_error_rad = debug_state.v3_pitch_error_rad;
  trace.v3_yaw_output_permille = debug_state.v3_yaw_output_permille;
  trace.v3_pitch_output_permille = debug_state.v3_pitch_output_permille;
  trace.v3_command_age_ms = debug_state.v3_command_age_ms;
  trace.v3_status_flags = debug_state.v3_status_flags;
  trace.v3_state_sample_valid = debug_state.v3_state_sample_valid;
  trace.v3_state_sequence = debug_state.v3_state_sequence;
  trace.v3_state_time_s = debug_state.v3_state_time_s;
  trace.v3_state_pose_epoch = debug_state.v3_state_pose_epoch;
  trace.v3_state_qw = debug_state.v3_state_qw;
  trace.v3_state_qx = debug_state.v3_state_qx;
  trace.v3_state_qy = debug_state.v3_state_qy;
  trace.v3_state_qz = debug_state.v3_state_qz;
  trace.v3_state_raw_q_norm = debug_state.v3_state_raw_q_norm;
  trace.v3_telemetry_valid = debug_state.v3_telemetry_valid;
  trace.v3_telemetry_sequence = debug_state.v3_telemetry_sequence;
  trace.v3_telemetry_time_s = debug_state.v3_telemetry_time_s;
  trace.v3_control_loop_dt_us = debug_state.v3_control_loop_dt_us;
  trace.v3_control_loop_dt_max_us = debug_state.v3_control_loop_dt_max_us;
  trace.v3_yaw_saturation_count = debug_state.v3_yaw_saturation_count;
  trace.v3_pitch_saturation_count = debug_state.v3_pitch_saturation_count;
  trace.v3_yaw_position_error_rad = debug_state.v3_yaw_position_error_rad;
  trace.v3_pitch_position_error_rad = debug_state.v3_pitch_position_error_rad;
  trace.v3_yaw_rate_error_rad_s = debug_state.v3_yaw_rate_error_rad_s;
  trace.v3_pitch_rate_error_rad_s = debug_state.v3_pitch_rate_error_rad_s;
  trace.v3_rx_crc_error_count = debug_state.v3_rx_crc_error_count;
  trace.v3_rx_drop_count = debug_state.v3_rx_drop_count;
  trace.v3_link_crc_errors_total = debug_state.v3_link_crc_errors_total;
  trace.v3_link_invalid_quaternion_frames_total =
    debug_state.v3_link_invalid_quaternion_frames_total;
  trace.v3_link_duplicate_state_frames_total =
    debug_state.v3_link_duplicate_state_frames_total;
  trace.v3_link_reordered_state_frames_total =
    debug_state.v3_link_reordered_state_frames_total;
  trace.v3_link_decode_invalid_state_frames_total =
    debug_state.v3_link_decode_invalid_state_frames_total;
  trace.v3_link_post_lock_unsynced_state_frames_total =
    debug_state.v3_link_post_lock_unsynced_state_frames_total;
  trace.v3_link_unsafe_rejected_state_frames_total =
    debug_state.v3_link_unsafe_rejected_state_frames_total;
  trace.v3_link_state_frames_total = debug_state.v3_link_state_frames_total;
  trace.v3_link_telemetry_frames_total = debug_state.v3_link_telemetry_frames_total;
  trace.v3_clock_offset_us = debug_state.v3_clock_offset_us;
  trace.v3_clock_rtt_us = debug_state.v3_clock_rtt_us;
  trace.v3_clock_sync_valid = debug_state.v3_clock_sync_valid;

  if (!detections.empty()) {
    const auto & detection = detections.front();
    trace.detection_confidence = detection.confidence;
    trace.quad_confidence = detection.quad_confidence;
    trace.detection_label = detection.label;
    trace.bbox_x = detection.bbox.x;
    trace.bbox_y = detection.bbox.y;
    trace.bbox_w = detection.bbox.width;
    trace.bbox_h = detection.bbox.height;
    trace.has_corners = detection.has_corners;
    if (detection.has_corners) {
      trace.corners = detection.corners;
    }
  }

  trace.target_type =
    track_result.targets.empty() ? "" : (track_result.targets.front().armor_type == auto_aim::ArmorType::big ? "armor_big" : "armor_small");
  if (debug_state.selected_observation_available) {
    trace.pnp_reprojection_error = debug_state.selected_observation_pnp_error;
    trace.pnp_valid = debug_state.selected_observation_pnp_valid;
    trace.pnp_used_bbox_fallback = debug_state.selected_observation_used_bbox_fallback;
  }
  return trace;
}

std::vector<std::string> FrameTrace::uart_trace_column_names()
{
  return {kUartTraceColumnNames.begin(), kUartTraceColumnNames.end()};
}

void FrameTrace::append_uart_trace_header(std::ostream & out)
{
  for (std::size_t i = 0; i < kUartTraceColumnNames.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    out << kUartTraceColumnNames[i];
  }
  out << ',';
}

void FrameTrace::append_uart_trace_row(std::ostream & out, const FrameTrace & trace)
{
  out << trace.uart_open << ','
      << trace.uart_legacy_fresh << ','
      << trace.uart_echo_fresh << ','
      << trace.uart_pose_fresh << ','
      << trace.uart_tx_ok << ','
      << trace.uart_tx_simulated << ','
      << trace.uart_tx_dropped_closed << ','
      << trace.uart_tx_short << ','
      << trace.uart_rx_bytes << ','
      << trace.uart_legacy_ok << ','
      << trace.uart_legacy_invalid << ','
      << trace.uart_echo_ok << ','
      << trace.uart_echo_invalid << ','
      << trace.uart_echo_duplicate << ','
      << trace.uart_echo_out_of_window << ','
      << trace.uart_noise_bytes << ','
      << trace.uart_buffered_bytes << ','
      << trace.uart_read_errors << ','
      << trace.uart_read_available_errors << ','
      << trace.uart_read_data_errors << ','
      << trace.uart_write_errors << ','
      << trace.uart_open_errors << ','
      << trace.transport_latency_ms << ','
      << csv_escape(trace.uart_last_error) << ',';
}

}  // namespace app
}  // namespace sf2
