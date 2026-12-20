#ifndef SF2_CPP__APP__V3_COMMAND_PUBLISHER_HPP
#define SF2_CPP__APP__V3_COMMAND_PUBLISHER_HPP

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "app/debug_frame_state.hpp"
#include "io/gimbal_v3_lite_runtime_link.hpp"
#include "protocol/aim_world_types.hpp"
#include "tracking/fire_controller.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace sf2
{
namespace app
{

struct V3CommandSnapshot
{
  protocol::GimbalReference reference;
  std::uint32_t vision_time_us = 0;
  int target_id = -1;
  std::optional<auto_aim::AimPoint> aim_point;
  // Mapping used while computing this snapshot, captured with the source pose.
  std::optional<std::uint64_t> clock_generation;
  // True when the aim came from prediction without a fresh observation (e.g.
  // tracker temp_lost): the aim keeps flowing but FIRE must stay low.
  bool fire_inhibited = false;
};

struct V3PublishRecord
{
  std::uint64_t transaction_sequence = 0;
  std::uint64_t dropped_events_total = 0;
  bool reference_sent = false;
  io::GimbalV3SendStatus send_status = io::GimbalV3SendStatus::failed;
  std::optional<protocol::GimbalReference> sent_reference;
  // Copied from the same snapshot as sent_reference, never from the drawing frame.
  std::optional<auto_aim::AimPoint> sent_aim_point;
  std::optional<io::GimbalV3StateSample> state_sample;
  std::optional<protocol::ControlTelemetry> telemetry;
  std::optional<io::GimbalV3TelemetrySample> telemetry_sample;
  tracking::FireDecision fire_decision;
  std::uint16_t command_sequence = 0;
  double clock_offset_us = 0.0;
  double clock_rtt_us = 0.0;
  bool clock_sync_valid = false;
  std::uint64_t link_crc_errors_total = 0;
  std::uint64_t link_invalid_quaternion_frames_total = 0;
  std::uint64_t link_duplicate_state_frames_total = 0;
  std::uint64_t link_reordered_state_frames_total = 0;
  std::uint64_t link_decode_invalid_state_frames_total = 0;
  std::uint64_t link_post_lock_unsynced_state_frames_total = 0;
  std::uint64_t link_unsafe_rejected_state_frames_total = 0;
  std::uint64_t link_state_frames_total = 0;
  std::uint64_t link_telemetry_frames_total = 0;
  double send_ms = 0.0;
};

class V3CommandPublisher
{
public:
  V3CommandPublisher(
    io::GimbalV3LiteRuntimeLink & link, tracking::FireController & fire_controller,
    bool control_enable, std::chrono::milliseconds publish_interval,
    bool autostart = true, std::chrono::milliseconds state_timeout = std::chrono::milliseconds(50),
    std::chrono::milliseconds snapshot_timeout = std::chrono::milliseconds(100),
    std::function<void()> pre_send_hook = {}, std::size_t record_capacity = 128,
    std::chrono::milliseconds aim_grace_timeout = std::chrono::milliseconds(40));
  ~V3CommandPublisher();

  V3CommandPublisher(const V3CommandPublisher &) = delete;
  V3CommandPublisher & operator=(const V3CommandPublisher &) = delete;

  void update(const V3CommandSnapshot & snapshot);
  void clear();
  // Brief pose anomaly: keep publishing the last valid aim angles (with the
  // FIRE bit held low) for at most aim_grace_timeout after that aim was
  // current. Does not drop the snapshot; a hard clear still can.
  void hold_last_aim();
  // 瞄准参考 slew 限幅(deg/s,0=禁用):z 噪声→pitch 指令低频摆→云台摆→
  // 运动模糊→检测闪断→TRACK_GRACE 冻结/恢复跳变的自持循环,从指令出口
  // 限速压制(specific_fire 生产实践 max_pitch_rate 同款)
  void set_aim_slew_limits(double pitch_dps, double yaw_dps);
  // 俯仰机械硬限位(deg, 抬头为正/低头为负, 与串口 aim_pitch_cdeg 及 HUD 一致)
  void set_aim_pitch_limits(double min_pitch_up_deg, double max_pitch_up_deg);
  void start();
  void stop();
  V3PublishRecord publish_once();
  V3PublishRecord latest_record() const;
  std::vector<V3PublishRecord> drain_records();
  std::vector<V3PublishRecord> stop_and_drain_records();
  std::uint64_t dropped_record_count() const;

private:
  struct StoredSnapshot
  {
    V3CommandSnapshot value;
    std::chrono::steady_clock::time_point updated_at;
    std::uint64_t generation = 0;
    std::vector<std::uint8_t> wire_identity;
    std::uint64_t clock_generation = 0;
  };

  struct SentCommand
  {
    std::uint16_t sequence = 0;
    protocol::GimbalReference reference;
    int target_id = -1;
    std::vector<std::uint8_t> wire_identity;
    std::optional<double> target_distance_m;
  };

  io::GimbalV3LiteRuntimeLink & link_;
  tracking::FireController & fire_controller_;
  bool control_enable_ = false;
  std::chrono::milliseconds publish_interval_;
  std::chrono::milliseconds state_timeout_;
  std::chrono::milliseconds snapshot_timeout_;
  std::chrono::milliseconds aim_grace_timeout_;
  double slew_pitch_dps_ = 0.0;
  double slew_yaw_dps_ = 0.0;
  std::optional<double> pitch_min_up_rad_;
  std::optional<double> pitch_max_up_rad_;
  bool has_last_sent_ = false;
  double last_sent_pitch_rad_ = 0.0;
  double last_sent_yaw_rad_ = 0.0;
  std::chrono::steady_clock::time_point last_sent_at_{};
  std::function<void()> pre_send_hook_;
  std::size_t record_capacity_ = 128;
  std::atomic<bool> stop_{true};
  std::thread thread_;
  mutable std::mutex publish_mutex_;
  mutable std::mutex snapshot_mutex_;
  mutable std::mutex record_mutex_;
  std::optional<StoredSnapshot> snapshot_;
  // True between hold_last_aim() and the next update()/clear()/grace expiry.
  bool hold_requested_ = false;
  V3PublishRecord latest_record_;
  std::deque<V3PublishRecord> records_;
  std::deque<SentCommand> sent_commands_;
  std::atomic<std::uint64_t> snapshot_generation_{0};
  std::uint64_t next_transaction_sequence_ = 1;
  std::uint64_t dropped_record_count_ = 0;
  bool fire_request_next_ = false;
  bool final_snapshot_recorded_ = false;

  static std::uint32_t vision_now_us();
  V3PublishRecord publish_once_impl(bool enforce_rate_limit);
  std::optional<SentCommand> acknowledged_command(
    const std::optional<io::GimbalV3StateSample> & state) const;
  void invalidate_fire_readiness();
  void store_record(V3PublishRecord & record);
  void record_final_snapshot();
  void run();
};

void populate_v3_debug(DebugFrameState & debug, const V3PublishRecord & record);
void clear_v3_transaction_debug(DebugFrameState & debug);

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__V3_COMMAND_PUBLISHER_HPP
