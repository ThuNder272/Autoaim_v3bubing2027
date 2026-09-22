#ifndef SF2_CPP__APP__V3_COMMAND_PUBLISHER_HPP
#define SF2_CPP__APP__V3_COMMAND_PUBLISHER_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <thread>

#include "app/debug_frame_state.hpp"
#include "io/gimbal_v3_link.hpp"
#include "protocol/gimbal_v3.hpp"
#include "tracking/fire_controller.hpp"

namespace sf2
{
namespace app
{

struct V3CommandSnapshot
{
  protocol::GimbalReference reference;
  std::uint32_t vision_time_us = 0;
  int target_id = -1;
};

struct V3PublishRecord
{
  bool reference_sent = false;
  io::GimbalV3SendStatus send_status = io::GimbalV3SendStatus::failed;
  std::optional<protocol::GimbalReference> sent_reference;
  std::optional<io::GimbalV3StateSample> state_sample;
  std::optional<protocol::ControlTelemetry> telemetry;
  tracking::FireDecision fire_decision;
  std::uint16_t command_sequence = 0;
  double clock_offset_us = 0.0;
  double clock_rtt_us = 0.0;
  double send_ms = 0.0;
};

class V3CommandPublisher
{
public:
  V3CommandPublisher(
    io::GimbalV3Link & link, tracking::FireController & fire_controller,
    bool control_enable, std::chrono::milliseconds publish_interval,
    bool autostart = true, std::chrono::milliseconds state_timeout = std::chrono::milliseconds(50));
  ~V3CommandPublisher();

  V3CommandPublisher(const V3CommandPublisher &) = delete;
  V3CommandPublisher & operator=(const V3CommandPublisher &) = delete;

  void update(const V3CommandSnapshot & snapshot);
  void clear();
  void start();
  void stop();
  V3PublishRecord publish_once();
  V3PublishRecord latest_record() const;

private:
  io::GimbalV3Link & link_;
  tracking::FireController & fire_controller_;
  bool control_enable_ = false;
  std::chrono::milliseconds publish_interval_;
  std::chrono::milliseconds state_timeout_;
  std::atomic<bool> stop_{true};
  std::thread thread_;
  mutable std::mutex publish_mutex_;
  mutable std::mutex snapshot_mutex_;
  mutable std::mutex record_mutex_;
  std::optional<V3CommandSnapshot> snapshot_;
  V3PublishRecord latest_record_;
  bool fire_request_next_ = false;

  static std::uint32_t vision_now_us();
  void run();
};

void populate_v3_debug(DebugFrameState & debug, const V3PublishRecord & record);

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__V3_COMMAND_PUBLISHER_HPP
