#ifndef SF2_CPP__APP__V3_TRACKING_SESSION_HPP
#define SF2_CPP__APP__V3_TRACKING_SESSION_HPP

#include "app/v3_frame_pipeline.hpp"
#include "tracking/auto_aim_bridge.hpp"

namespace sf2::app
{
struct V3TrackingUpdate
{
  std::optional<V3MatchedFrame> source;
  tracking::TrackResult track;
};

// Visual-thread coordinator. Publication remains owned by Runtime.
class V3TrackingSession
{
public:
  explicit V3TrackingSession(tracking::AutoAimBridge & bridge) : bridge_(bridge) {}
  bool observe(const V3FrameContext & context);
  void enqueue(V3PendingFrame frame, const V3FrameContext & context);
  V3TrackingUpdate process(
    const V3FrameContext & context, const V3FramePipeline::PoseLookup & lookup,
    const std::function<V3FrameContext()> & recheck,
    const std::function<std::optional<std::uint32_t>(std::uint32_t)> & ec_time,
    double bullet_speed, bool catch_up_to_wall_clock);
  bool current(const V3MatchedFrame & source, const V3FrameContext & context) const;
  static bool usable_state(const V3FrameContext & context);
  const V3FramePipeline & pipeline() const { return pipeline_; }
  std::optional<std::uint16_t> epoch() const { return epoch_; }
  std::optional<std::chrono::steady_clock::time_point> last_matched_time() const
  { return last_matched_time_; }
  std::uint64_t epoch_resets() const { return epoch_resets_; }
  std::uint64_t gap_resets() const { return gap_resets_; }

private:
  tracking::AutoAimBridge & bridge_;
  V3FramePipeline pipeline_;
  std::optional<std::uint64_t> generation_;
  std::optional<std::uint16_t> epoch_;
  std::optional<std::chrono::steady_clock::time_point> last_matched_time_;
  std::uint64_t epoch_resets_ = 0;
  std::uint64_t gap_resets_ = 0;
};
}  // namespace sf2::app
#endif
