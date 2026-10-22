#ifndef SF2_CPP__APP__V3_FRAME_PIPELINE_HPP
#define SF2_CPP__APP__V3_FRAME_PIPELINE_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "app/profiler.hpp"
#include "io/gimbal_v3_lite_runtime_link.hpp"
#include "vision/detection_types.hpp"

namespace sf2::app
{

struct V3PendingFrame
{
  cv::Mat image;
  std::vector<vision::Detection2D> detections;
  std::uint64_t frame_id = 0;
  std::chrono::steady_clock::time_point timestamp;
  std::uint64_t clock_generation = 0;
  std::optional<std::uint16_t> pose_epoch;
  FrameTimings detector_timings;
};

struct V3FrameContext
{
  std::chrono::steady_clock::time_point now;
  bool clock_sync_valid = false;
  std::uint64_t clock_generation = 0;
  std::optional<io::GimbalV3StateSample> state;
  std::chrono::milliseconds state_timeout{50};
};

struct V3MatchedFrame
{
  V3PendingFrame frame;
  io::GimbalV3Pose pose;
};

struct V3FramePipelineCounters
{
  std::uint64_t dropped_expired = 0;
  std::uint64_t dropped_overflow = 0;
  std::uint64_t dropped_generation = 0;
  std::uint64_t dropped_epoch = 0;
  std::uint64_t dropped_superseded = 0;
};

class V3FramePipeline
{
public:
  using PoseLookup = std::function<std::optional<io::GimbalV3Pose>(std::uint32_t)>;

  // Owns a clone of the original image, bounded to the four newest source times.
  void enqueue(V3PendingFrame frame);
  std::optional<V3MatchedFrame> take_latest_ready(
    const V3FrameContext & context, const PoseLookup & lookup);
  std::optional<V3PendingFrame> take_latest_held(const V3FrameContext & context);
  // Discards pending units; audit counters and the consumed-time watermark persist.
  void clear();
  std::size_t pending_size() const;
  const V3FramePipelineCounters & counters() const;

private:
  std::deque<V3PendingFrame> pending_;
  std::optional<std::chrono::steady_clock::time_point> last_consumed_timestamp_;
  V3FramePipelineCounters counters_;
};

}  // namespace sf2::app

#endif  // SF2_CPP__APP__V3_FRAME_PIPELINE_HPP
