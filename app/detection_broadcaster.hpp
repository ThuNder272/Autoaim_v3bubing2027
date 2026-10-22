#ifndef SF2_CPP__APP__DETECTION_BROADCASTER_HPP
#define SF2_CPP__APP__DETECTION_BROADCASTER_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "vision/detection_types.hpp"

namespace sf2
{
namespace app
{

// Per-frame UDP JSON broadcast of the detector output for the custom 图传 UI
// client (boxes + robot id; the client overlays referee HP itself).
// Fire-and-forget: the socket is non-blocking and any send/socket error only
// warns once, so a missing receiver can never stall the aim loop.
class DetectionBroadcaster
{
public:
  explicit DetectionBroadcaster(const std::string & config_path);
  ~DetectionBroadcaster();
  DetectionBroadcaster(const DetectionBroadcaster &) = delete;
  DetectionBroadcaster & operator=(const DetectionBroadcaster &) = delete;

  bool enabled() const;

  void publish(
    std::uint64_t frame_id, std::uint64_t timestamp_us, int image_width, int image_height,
    const std::vector<vision::Detection2D> & detections, const std::string & enemy_color,
    const std::string & status, double fps);

private:
  bool enabled_ = false;
  int fd_ = -1;
  std::uint32_t dest_addr_ = 0;  // sockaddr_in.sin_addr, network byte order
  std::uint16_t port_ = 12000;
  int max_targets_ = 12;
  std::uint64_t sent_packets_ = 0;
  std::uint64_t dropped_packets_ = 0;
  bool warned_ = false;
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__DETECTION_BROADCASTER_HPP
