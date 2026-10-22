#ifndef SF2_CPP__IO__GIMBAL_V3_LITE_LINK_HPP
#define SF2_CPP__IO__GIMBAL_V3_LITE_LINK_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "gimbal_v3_lite_wire.h"
#include "io/clock_sync_estimator.hpp"
#include "protocol/gimbal_v3_lite.hpp"

namespace sf2::io
{

struct GimbalV3LitePose
{
  std::uint8_t pose_epoch = 0;
  std::uint32_t vision_time_us = 0;
  Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
  std::chrono::steady_clock::time_point received_at{};
  std::uint64_t clock_generation = 0;
  bool interpolated = false;
  double yaw_rate_rad_s = 0.0;
  double pitch_down_rate_rad_s = 0.0;
};

struct GimbalV3LiteStateSample
{
  protocol::GimbalPoseState state;
  std::uint32_t vision_time_us = 0;
  std::chrono::steady_clock::time_point received_at{};
  std::uint64_t clock_generation = 0;
};

struct GimbalV3LiteCounters
{
  std::uint64_t rx_bytes = 0;
  std::uint64_t tx_bytes = 0;
  std::uint64_t command_frames = 0;
  std::uint64_t pose_frames = 0;
  std::uint64_t sync_requests = 0;
  std::uint64_t sync_responses = 0;
  std::uint64_t invalid_pose_frames = 0;
  std::uint64_t duplicate_pose_frames = 0;
  std::uint64_t reordered_pose_frames = 0;
  std::uint64_t crc_errors = 0;
  std::uint64_t type_errors = 0;
  std::uint64_t rate_limited_commands = 0;
  std::uint64_t write_errors = 0;
  std::uint64_t read_errors = 0;
  std::string last_error;
};

enum class GimbalV3LiteSendStatus {sent, rate_limited, canceled, unavailable, failed};

struct GimbalV3LiteSendResult
{
  GimbalV3LiteSendStatus status = GimbalV3LiteSendStatus::failed;
  protocol::AbsoluteAimCommand command;
  bool sent() const { return status == GimbalV3LiteSendStatus::sent; }
};

class GimbalV3LiteLink
{
public:
  explicit GimbalV3LiteLink(const std::string & device, int baud = 115200);
  ~GimbalV3LiteLink();
  GimbalV3LiteLink(const GimbalV3LiteLink &) = delete;
  GimbalV3LiteLink & operator=(const GimbalV3LiteLink &) = delete;

  GimbalV3LiteSendResult send_checked(
    protocol::AbsoluteAimCommand command, std::uint32_t reference_vision_time_us,
    const std::function<bool()> & still_valid = {}, bool enforce_rate_limit = true);
  std::optional<GimbalV3LitePose> pose_at(std::uint32_t vision_time_us) const;
  std::optional<GimbalV3LiteStateSample> latest_state_sample() const;
  bool state_fresh() const;
  bool clock_sync_valid() const;
  std::uint64_t clock_sync_generation() const;
  std::int64_t clock_sync_remaining_us() const;
  std::optional<std::uint32_t> ec_time_for(std::uint32_t vision_time_us) const;
  double clock_offset_us() const;
  double clock_rtt_us() const;
  GimbalV3LiteCounters counters() const;
  void stop_reader();

private:
  enum class WriteResult {success, canceled, failed};
  int fd_ = -1;
  int baud_ = 115200;
  std::atomic<bool> stop_{false};
  std::thread reader_;
  mutable std::mutex tx_mutex_;
  mutable std::mutex sync_mutex_;
  mutable std::mutex state_mutex_;
  mutable std::mutex counters_mutex_;
  ClockSyncEstimator clock_sync_{3};
  std::deque<GimbalV3LiteStateSample> states_;
  std::optional<GimbalV3LiteStateSample> latest_state_;
  std::chrono::steady_clock::time_point last_command_tx_{};
  std::chrono::steady_clock::time_point next_sync_{};
  std::uint16_t command_sequence_ = 0;
  std::optional<std::uint8_t> command_sequence_epoch_;
  std::uint8_t sync_id_ = 0;
  std::deque<std::pair<std::uint8_t, std::uint32_t>> pending_syncs_;
  gimbal_v3_lite_parser_t parser_{};
  GimbalV3LiteCounters counters_;

  static std::uint32_t vision_now_us();
  void read_loop();
  void maybe_send_sync();
  void process_frame(const gimbal_v3_lite_frame_t & frame);
  void process_pose(
    const gimbal_v3_lite_frame_t & frame,
    std::chrono::steady_clock::time_point received_at);
  void process_sync_response(const gimbal_v3_lite_frame_t & frame);
  WriteResult write_full_locked(
    const std::vector<std::uint8_t> & bytes, const char * purpose,
    std::chrono::milliseconds timeout,
    const std::function<bool()> & still_valid = {});
  void record_error(const std::string & error, bool write_error);
};

}  // namespace sf2::io

#endif
