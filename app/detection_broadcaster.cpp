#include "app/detection_broadcaster.hpp"

#include <yaml-cpp/yaml.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace sf2
{
namespace app
{

namespace
{

std::string build_packet_json(
  std::uint64_t frame_id, std::uint64_t timestamp_us, int image_width, int image_height,
  const std::vector<vision::Detection2D> & detections, int max_targets,
  const std::string & enemy_color, const std::string & status, double fps)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "{\"type\":\"sf2_detections\",\"ver\":1"
      << ",\"frame_id\":" << frame_id
      << ",\"ts_us\":" << timestamp_us
      << ",\"width\":" << image_width
      << ",\"height\":" << image_height
      << ",\"enemy_color\":\"" << enemy_color << "\""
      << ",\"status\":\"" << status << "\""
      << ",\"fps\":" << fps
      << ",\"detections\":[";
  const auto count = std::min<int>(static_cast<int>(detections.size()), max_targets);
  for (int i = 0; i < count; ++i) {
    const auto & det = detections[static_cast<std::size_t>(i)];
    if (i != 0) {
      oss << ',';
    }
    oss << "{\"bbox\":[" << det.bbox.x << ',' << det.bbox.y << ',' << det.bbox.width << ','
        << det.bbox.height << ']';
    if (det.has_corners) {
      oss << ",\"corners\":[";
      for (std::size_t c = 0; c < det.corners.size(); ++c) {
        if (c != 0) {
          oss << ',';
        }
        oss << '[' << det.corners[c].x << ',' << det.corners[c].y << ']';
      }
      oss << ']';
    }
    oss << ",\"color_id\":" << det.color_id
        << ",\"num_id\":" << det.num_id
        << ",\"label\":\"" << det.label << "\""
        << ",\"conf\":" << det.confidence
        << ",\"quad_conf\":" << det.quad_confidence
        << '}';
  }
  oss << "]}";
  return oss.str();
}

}  // namespace

DetectionBroadcaster::DetectionBroadcaster(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  const auto section = yaml["udp_broadcast"];
  enabled_ = section && section["enabled"] && section["enabled"].as<bool>();
  if (!enabled_) {
    return;
  }

  const auto ip = section["ip"] ? section["ip"].as<std::string>() : "255.255.255.255";
  port_ = static_cast<std::uint16_t>(section["port"] ? section["port"].as<int>() : 12000);
  max_targets_ = section["max_targets"] ? section["max_targets"].as<int>() : 12;
  if (max_targets_ < 0) {
    max_targets_ = 0;
  }

  if (::inet_pton(AF_INET, ip.c_str(), &dest_addr_) != 1) {
    std::fprintf(
      stderr, "[detection_broadcaster] invalid udp_broadcast.ip '%s', broadcast disabled\n",
      ip.c_str());
    enabled_ = false;
    return;
  }

  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) {
    std::fprintf(stderr, "[detection_broadcaster] socket() failed, broadcast disabled\n");
    enabled_ = false;
    return;
  }
  // 允许 255.255.255.255 / 定向广播地址。
  int broadcast = 1;
  ::setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));

  std::fprintf(
    stderr, "[detection_broadcaster] enabled, target %s:%u\n", ip.c_str(),
    static_cast<unsigned>(port_));
}

DetectionBroadcaster::~DetectionBroadcaster()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

bool DetectionBroadcaster::enabled() const
{
  return enabled_;
}

void DetectionBroadcaster::publish(
  std::uint64_t frame_id, std::uint64_t timestamp_us, int image_width, int image_height,
  const std::vector<vision::Detection2D> & detections, const std::string & enemy_color,
  const std::string & status, double fps)
{
  if (!enabled_ || fd_ < 0) {
    return;
  }

  const auto json = build_packet_json(
    frame_id, timestamp_us, image_width, image_height, detections, max_targets_, enemy_color,
    status, fps);
  sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port_);
  addr.sin_addr.s_addr = dest_addr_;
  const auto sent = ::sendto(
    fd_, json.data(), json.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  if (sent < 0) {
    ++dropped_packets_;
    if (!warned_) {
      warned_ = true;
      std::fprintf(
        stderr, "[detection_broadcaster] sendto failed (%s); further errors suppressed\n",
        std::strerror(errno));
    }
    return;
  }
  ++sent_packets_;
}

}  // namespace app
}  // namespace sf2
