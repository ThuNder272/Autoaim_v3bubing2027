#ifndef SF2_CPP__TRACKING__AUTO_AIM_BRIDGE_HPP
#define SF2_CPP__TRACKING__AUTO_AIM_BRIDGE_HPP

#include <chrono>
#include <cstdint>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "protocol/armor_packet.hpp"
#include "protocol/gimbal_v3.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tracking/absolute_aim_reference.hpp"
#include "tracking/bridge_config.hpp"
#include "vision/detection_types.hpp"

namespace sf2
{
namespace tracking
{

class AutoAimBridgeTestPeer;

struct TrackResult
{
  protocol::AimPacketCommand legacy_command;
  std::optional<protocol::GimbalReference> absolute_reference;
  std::optional<std::uint32_t> absolute_reference_vision_time_us;
  // Independent ballistic/geometry evidence for the selected reference sample.
  std::optional<auto_aim::AimPoint> absolute_aim_point;
  std::list<auto_aim::Armor> armors;
  std::list<auto_aim::Target> targets;
  std::vector<std::vector<cv::Point2f>> tracked_polygons;
  std::vector<cv::Point2f> aim_polygon;
  std::vector<cv::Point2f> preview_polygon;
  cv::Point aim_center {};
  cv::Point preview_center {};
  bool aim_valid = false;
  bool preview_available = false;
  double aim_distance_m = 0.0;
  // 弹道超抬高角(上正,rad):aim 候选弹道解算仰角 − 装甲板几何仰角。
  // 像素闭环把它叠进 look pitch,稳态枪口轴线高于装甲板视线该角度;
  // 用于现场对照"理论补偿 vs 实测偏高",判别弹速/静态偏差来源。
  double aim_pitch_drop_rad = 0.0;
  double preview_distance_m = 0.0;
  std::string aim_source = "none";
  std::string aim_block_reason = "no_target";
  int aim_selected_armor_id = -1;
  int aim_command_armor_id = -1;
  double aim_center_delta_px = -1.0;
  std::string preview_source = "none";
  int preview_selected_armor_id = -1;
  double preview_center_delta_px = -1.0;
  double preview_reuse_age_ms = -1.0;
  double preview_dt_ms = 0.0;
  std::string tracker_state = "lost";
  int tracker_confirmed_armor_id = -1;
  double tracker_selected_area_ratio = 0.0;
  double tracker_selected_score = 1e10;
  bool tracker_keep_last_id = false;
  bool selected_observation_available = false;
  int selected_observation_armor_id = -1;
  bool selected_observation_pnp_valid = false;
  double selected_observation_pnp_error = -1.0;
  bool selected_observation_used_bbox_fallback = false;
  std::string pnp_source = "none";
  bool spin_mode = false;
  double target_angular_speed_rad_s = 0.0;
  // 清单 6.5:关联/NIS 调试透传(供 frame_trace 落盘)。
  // score 模式下 assoc_d2/assoc_gate_pass 保持 0/false;n_updated_armors 语义见
  // Tracker::DebugSelectionInfo。last_update_nis 取目标 EKF 最近一次 update 的
  // data["nis"](先验 innovation 语义,清单 6.1)。
  double assoc_d2 = 0.0;
  bool assoc_gate_pass = false;
  int n_updated_armors = 0;
  double last_update_nis = 0.0;
};

class AutoAimBridge
{
public:
  explicit AutoAimBridge(
    const std::string & config_path, const std::string & enemy_color_override = "");
  ~AutoAimBridge();

  void set_gimbal_quaternion(const Eigen::Quaterniond & q);
  void set_gimbal_rotation(const Eigen::Matrix3d & rotation);
  void set_gimbal_euler_deg(double yaw_deg, double pitch_deg);
  void set_command_euler_deg(double yaw_deg, double pitch_deg);
  void set_absolute_reference_context(
    std::uint16_t pose_epoch, std::uint32_t reference_time_ec_us, bool fire_request,
    bool time_sync_valid = true);

  TrackResult process_frame(
    const cv::Mat & frame, const std::vector<vision::Detection2D> & detections,
    std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool catch_up_to_wall_clock = true);

private:
  friend class AutoAimBridgeTestPeer;

  struct CandidateSelection
  {
    const auto_aim::AimPoint * aim_point = nullptr;
    std::vector<cv::Point2f> polygon;
    cv::Point center {};
    double distance = 0.0;
    double delta_fallback = 0.0;
    double delta_previous = 0.0;
    double score = 0.0;
    bool raw_preview = false;
  };

  protocol::AimPacketCommand build_legacy_relative_command_for_selected(
    const CandidateSelection & selected, const std::list<auto_aim::Armor> & armors,
    const auto_aim::Target & target, std::chrono::steady_clock::time_point timestamp);

  std::string flattened_config_path_;
  std::unique_ptr<auto_aim::Solver> solver_;
  std::unique_ptr<auto_aim::Tracker> tracker_;
  std::unique_ptr<auto_aim::Aimer> aimer_;
  config::SerialProtocol protocol_ = config::SerialProtocol::legacy_relative_v1;
  std::uint16_t pose_epoch_ = 0;
  std::uint32_t reference_time_ec_us_ = 0;
  bool fire_request_ = false;
  bool time_sync_valid_ = false;
  bool enable_velocity_feedforward_ = false;
  bool enable_acceleration_feedforward_ = false;
  AngularDerivativeFilter derivative_filter_{{}};
  bool use_detector_corners_ = true;
  double bbox_shrink_ = 1.0;
  double aim_detection_delta_base_px_ = 140.0;
  double aim_detection_delta_min_px_ = 120.0;
  double aim_detection_delta_max_px_ = 220.0;
  double aim_detection_delta_nominal_scale_px_ = 56.0;
  double aim_max_jump_delta_px_ = 120.0;
  double preview_max_jump_delta_px_ = 220.0;
  double preview_dt_s_ = 0.12;
  double preview_observed_gate_px_ = 180.0;
  double preview_smooth_guard_px_ = 80.0;
  double preview_smooth_alpha_ = 0.35;
  double aim_stickiness_bonus_px_ = 50.0;
  double preview_tracker_bonus_px_ = 35.0;
  double aim_tracker_bonus_px_ = 60.0;
  double aim_preview_consensus_bonus_px_ = 45.0;
  double aim_pending_switch_penalty_px_ = 60.0;
  double aim_command_switch_cooldown_s_ = 0.0;
  // pitch 静态偏置(rad,正=压低枪口):aim/auto_aim.pitch_offset_deg,与 Aimer 的
  // point.pitch = traj.pitch − pitch_offset 同号。像素闭环里吸收相机-枪管安装
  // 平行度/主点标定/检测框中心等恒定角偏差;2026-09-13 弹速 23→40 判别实验
  // 确认瞄高为恒定角偏差(与弹道补偿量无关),偏置须作用在伺服平衡点上。
  double aim_pitch_offset_rad_ = 0.0;
  // yaw 静态偏置(rad,正=瞄左,与 Aimer 的 yaw_offset 同号):吸收横向安装
  // 平行度/主点 cx/枪管横移/弹道侧漂等恒定水平角偏差。打偏左→填负值。
  double aim_yaw_offset_rad_ = 0.0;
  bool relative_position_yaw_control_ = false;
  double aim_reuse_timeout_s_ = 0.18;
  double preview_reuse_timeout_s_ = 0.45;
  bool has_last_aim_ = false;
  int last_aim_armor_id_ = -1;
  int pending_aim_switch_armor_id_ = -1;
  int pending_aim_switch_count_ = 0;
  cv::Point last_aim_center_ {};
  std::vector<cv::Point2f> last_aim_polygon_;
  double last_aim_distance_m_ = 0.0;
  double last_aim_pitch_drop_rad_ = 0.0;
  double last_aim_yaw_deg_ = 0.0;
  double last_aim_pitch_deg_ = 0.0;
  bool has_gimbal_pose_ = false;
  double gimbal_yaw_deg_ = 0.0;
  double gimbal_pitch_deg_ = 0.0;
  // 云台自运动补偿:上一帧枪口姿态,用于计算传给 Tracker 的 ΔR/Δψ
  bool has_prev_gimbal_pose_ = false;
  double prev_gimbal_yaw_deg_ = 0.0;
  Eigen::Matrix3d prev_gimbal_R_ = Eigen::Matrix3d::Identity();
  std::chrono::steady_clock::time_point last_aim_timestamp_ {};
  std::chrono::steady_clock::time_point last_command_switch_timestamp_ {};

  // ---- 第 1 步:定幅脉冲+占空比调制+速度前馈 --------------------------------
  // 实测(2026-09-12,生产 trace 离线辨识)该 EC 是 bang-bang 执行器:
  // yaw 死区 D+≈2.2°(左)/D-≈1.8°(右),过阈值后 10~20°/s 近恒速,幅值不是
  // 控制量。原 0.55 阻尼幅值指令一半时间低于死区(贴零占比 44%),且左右
  // 阈值不对称导致启动右偏/向左顿挫。改为:需要修正时发定幅脉冲(幅值取
  // 高于两侧死区),否则发 0;脉冲密度即等效转速。前馈把目标角速度×总延迟
  // 叠加进修正量,启动死时由 ~366ms 收敛到链路延迟量级。
  bool pulse_modulation_enable_ = false;
  double pulse_cmd_on_yaw_deg_ = 3.0;
  double pulse_cmd_max_yaw_deg_ = 8.0;
  double pulse_yaw_proportional_gain_ = 0.6;
  double pulse_cmd_on_pitch_deg_ = 3.0;  // 俯仰静摩擦死区实测 ≥1.9°,留余量
  // 上/下不对称幅度:向上死区 ~2.7° 需大幅拉入;向下死区 ~1.5°,温和幅度
  // 防过冲(震荡幅度主要由向下冲刺的过冲贡献)。<=0 时沿用单一幅度键。
  double pulse_cmd_on_pitch_up_deg_ = -1.0;
  double pulse_cmd_on_pitch_down_deg_ = -1.0;
  double pulse_rate_on_yaw_dps_ = 12.0;
  double pulse_rate_on_pitch_dps_ = 6.0;
  // 静止带:脉冲静默期误差不越带就不起振(发零刹停),云台完全静止才好开火;
  // 带宽即"静止 vs 压靶精度"的折中,EC 侧 MIT kp 提高后可收紧。
  double pulse_settle_band_yaw_deg_ = 0.6;
  double pulse_settle_band_pitch_deg_ = 0.6;
  bool lead_enable_ = true;
  double lead_comm_exec_ms_ = 85.0;
  bool lead_include_fly_time_ = true;
  // 停止预判:持续旋转中提前关断的滑行时间(实测 p50≈90ms)与像素前馈开关
  double stop_coast_ms_ = 90.0;
  // 预判缩放与封顶(2026-09-13 用户反馈"跟不灵敏"教训):全额预判 ≈2.1°,
  // 等于给跟随加 2° 误差容忍带,云台习惯性落后才追。缩放+封顶保留防过冲
  // 余量的同时不吞响应速度。scale=0 即完全关闭预判。
  double stop_anticipation_scale_ = 0.3;
  double stop_anticipation_cap_deg_ = 0.6;
  bool lead_pixel_enable_ = true;
  // 调制器运行状态:EMA 平滑后的期望修正量 + 防 chatter 状态机计数
  double yaw_delta_ema_ = 0.0;
  int pulse_last_on_sign_ = 0;
  int pulse_out_run_ = 0;
  int pulse_zero_run_ = 100;  // 启动即视为已充分静默,首个脉冲不受换向静默约束
  // pitch 与 yaw 同源的脉冲机构状态(EMA + 滑行预判 + 防抖)
  double pitch_delta_ema_ = 0.0;
  // pitch 命令形态(默认脉冲,尊重生产配置 2026-09-12 台架调参;EC LOCK 的
  // pitch 为增量位置伺服但电机静摩擦使小步趴住,台架验证需脉冲;连续模式用
  // pitch_pulse_mode=false 显式开启试验)
  bool pitch_pulse_mode_ = true;
  double pitch_continuous_gain_ = 0.6;
  double pitch_continuous_max_deg_ = 4.0;
  int pitch_pulse_last_on_sign_ = 0;
  int pitch_pulse_out_run_ = 0;
  int pitch_pulse_zero_run_ = 100;
  bool has_prev_frame_timestamp_ = false;
  std::chrono::steady_clock::time_point prev_frame_timestamp_ {};
  bool has_last_preview_ = false;
  int last_preview_armor_id_ = -1;
  cv::Point last_preview_center_ {};
  std::vector<cv::Point2f> last_preview_polygon_;
  double last_preview_distance_m_ = 0.0;
  std::chrono::steady_clock::time_point last_preview_timestamp_ {};

  double adaptive_detection_gate_px(
    double observed_scale_px, const std::vector<cv::Point2f> & polygon,
    bool same_control_armor) const;

  static constexpr int kAimSwitchConfirmFrames = 3;

};

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__AUTO_AIM_BRIDGE_HPP
