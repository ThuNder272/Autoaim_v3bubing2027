#ifndef SF2_CPP__APP__YAW_CONTINUITY_HPP
#define SF2_CPP__APP__YAW_CONTINUITY_HPP

#include <chrono>
#include <deque>

namespace sf2
{
namespace app
{

// yaw 轴水平移动连续性监测(滚动窗口,写进 frame_trace 供离线判读)。
//
// 要回答的问题:云台跟水平移动目标时"顿不顿、卡在哪"。四个指标:
//   stall_pct        目标在动但云台 |ω|<1°/s 的占比 —— 顿挫主指标
//   stop_rate        转动→停住的切换频率(次/s) —— 走走停停的节奏
//   cmd_on_pct       |yaw 指令| 过阈值的帧占比 —— 调制器占空比
//   exec_mismatch_pct 指令已发但云台不动的帧占比 —— EC 执行故障指示器
//                    (mode 掉线/死区过大/驱动锁死时飙到 100%)
//
// 输入每帧一次 push();各阈值与实测标定对齐:死区 1.8~2.2°、贴零判定 1°/s、
// 目标在动阈值 0.05 rad/s(≈2.9°/s,来自 EKF 角速度)。
struct YawContinuitySample
{
  double rate_smooth_dps = 0.0;
  bool target_moving = false;
  bool cmd_on = false;
  double t_seconds = 0.0;
};

struct YawContinuityStats
{
  bool valid = false;             // 窗口样本不足时 false,输出 -1 占位
  double rate_smooth_dps = 0.0;   // 当前平滑云台转速(°/s,带符号)
  double stall_pct = -1.0;        // 目标动而云台停的占比 %(仅目标在动帧)
  double stop_rate = -1.0;        // 转→停 切换频率 次/s
  double cmd_on_pct = -1.0;       // 指令占空比 %
  double exec_mismatch_pct = -1.0; // 发指令但不动占比 %(全部帧)
};

class YawContinuityMonitor
{
public:
  // window_s: 统计窗口;stall_dps: 贴零判定;cmd_on_deg: 指令在判定;
  // target_moving_rad_s: 目标在动判定(EKF 角速度)。
  YawContinuityMonitor(
    double window_s = 2.0, double stall_dps = 1.0, double cmd_on_deg = 1.5,
    double target_moving_rad_s = 0.05);

  // 每帧调用。feedback_yaw_deg 为 EC 反馈角,cmd_yaw_deg 为本帧下发指令,
  // target_omega_rad_s 为 EKF 目标角速度。
  void push(
    std::chrono::steady_clock::time_point timestamp, double feedback_yaw_deg, double cmd_yaw_deg,
    double target_omega_rad_s, bool has_target);

  YawContinuityStats stats() const;

private:
  double window_s_;
  double stall_dps_;
  double cmd_on_deg_;
  double target_moving_rad_s_;
  bool has_prev_ = false;
  double prev_yaw_deg_ = 0.0;
  double rate_ema_dps_ = 0.0;
  std::chrono::steady_clock::time_point prev_timestamp_ {};
  std::deque<YawContinuitySample> window_;
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__YAW_CONTINUITY_HPP
