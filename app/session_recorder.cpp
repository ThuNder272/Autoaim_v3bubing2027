#include "app/session_recorder.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <filesystem>
#include <iostream>

namespace sf2
{
namespace app
{

SessionRecorder::SessionRecorder(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  const auto recording = yaml["recording"];
  enabled_ = recording && recording["enabled"] && recording["enabled"].as<bool>();
  if (!enabled_) {
    return;
  }

  output_dir_ =
    recording["output_dir"] ? resolve_path(config_path, recording["output_dir"].as<std::string>()) : "";
  raw_video_path_ =
    recording["raw_video_path"] ? resolve_path(config_path, recording["raw_video_path"].as<std::string>()) : "";
  frame_index_path_ = recording["frame_index_path"]
                        ? resolve_path(config_path, recording["frame_index_path"].as<std::string>())
                        : "";
  codec_ = recording["codec"] ? recording["codec"].as<std::string>() : "MJPG";
  frame_stride_ = std::max(1, recording["frame_stride"] ? recording["frame_stride"].as<int>() : 1);
  flush_interval_ =
    std::max(1, recording["flush_interval"] ? recording["flush_interval"].as<int>() : 30);
  max_duration_s_ =
    recording["max_duration_s"] ? std::max(0.0, recording["max_duration_s"].as<double>()) : 20.0;

  double source_fps = 0.0;
  if (recording["video_fps"]) {
    source_fps = recording["video_fps"].as<double>();
  } else if (yaml["camera"] && yaml["camera"]["frame_rate"]) {
    source_fps = yaml["camera"]["frame_rate"].as<double>();
  }
  if (source_fps <= 1.0) {
    source_fps = 60.0;
  }
  video_fps_ = std::max(1.0, source_fps / static_cast<double>(frame_stride_));

  try {
    if (!output_dir_.empty()) {
      std::filesystem::create_directories(output_dir_);
    }
    if (raw_video_path_.empty() && !output_dir_.empty()) {
      raw_video_path_ = (std::filesystem::path(output_dir_) / "camera_raw.avi").string();
    }
    if (frame_index_path_.empty() && !output_dir_.empty()) {
      frame_index_path_ = (std::filesystem::path(output_dir_) / "frame_index.csv").string();
    }
    if (raw_video_path_.empty() || frame_index_path_.empty()) {
      enabled_ = false;
      std::cerr << "[recording] disabled: raw_video_path or frame_index_path is empty" << std::endl;
      return;
    }
    const auto raw_video_parent = std::filesystem::path(raw_video_path_).parent_path();
    if (!raw_video_parent.empty()) {
      std::filesystem::create_directories(raw_video_parent);
    }
    const auto frame_index_parent = std::filesystem::path(frame_index_path_).parent_path();
    if (!frame_index_parent.empty()) {
      std::filesystem::create_directories(frame_index_parent);
    }

    frame_index_stream_.open(frame_index_path_, std::ios::out | std::ios::trunc);
    if (!frame_index_stream_.is_open()) {
      enabled_ = false;
      std::cerr << "[recording] failed to open " << frame_index_path_ << std::endl;
      return;
    }
    frame_index_stream_ << "frame_id,timestamp_s,video_written,recorded_frame_index\n";
    std::cout << "[recording] raw_video=" << raw_video_path_ << " frame_index=" << frame_index_path_
              << " fps=" << video_fps_ << " stride=" << frame_stride_ << std::endl;
  } catch (const std::exception & e) {
    enabled_ = false;
    std::cerr << "[recording] failed to initialize session recorder: " << e.what() << std::endl;
  }
}

SessionRecorder::~SessionRecorder()
{
  flush();
  if (writer_.isOpened()) {
    writer_.release();
  }
}

bool SessionRecorder::enabled() const
{
  return enabled_ && frame_index_stream_.is_open();
}

void SessionRecorder::write_frame(
  std::uint64_t frame_id, std::chrono::steady_clock::time_point timestamp, const cv::Mat & frame)
{
  if (!enabled()) {
    return;
  }

  if (first_timestamp_ == std::chrono::steady_clock::time_point::min()) {
    first_timestamp_ = timestamp;
  }
  if (!limit_reached_ && max_duration_s_ > 0.0) {
    const auto elapsed_s = std::chrono::duration<double>(timestamp - first_timestamp_).count();
    if (elapsed_s > max_duration_s_) {
      limit_reached_ = true;
      std::cout << "[recording] reached max_duration_s=" << max_duration_s_ << ", keeping frame index only"
                << std::endl;
    }
  }

  const bool should_write = !limit_reached_ && (observed_frames_ % static_cast<std::uint64_t>(frame_stride_) == 0);
  int recorded_frame_index = -1;
  bool video_written = false;
  if (should_write) {
    if (!writer_ready_) {
      open_writer(frame.size());
    }
    if (writer_ready_) {
      writer_.write(frame);
      recorded_frame_index = recorded_frame_index_++;
      video_written = true;
    }
  }

  write_frame_index(frame_id, timestamp, video_written, recorded_frame_index);
  ++observed_frames_;
}

void SessionRecorder::flush()
{
  if (frame_index_stream_.is_open()) {
    frame_index_stream_.flush();
    pending_frame_index_writes_ = 0;
  }
}

std::string SessionRecorder::resolve_path(const std::string & config_path, const std::string & raw_path)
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

double SessionRecorder::timestamp_to_seconds(std::chrono::steady_clock::time_point timestamp)
{
  return std::chrono::duration<double>(timestamp.time_since_epoch()).count();
}

void SessionRecorder::open_writer(const cv::Size & frame_size)
{
  if (!enabled() || writer_ready_) {
    return;
  }
  const auto codec = codec_.size() >= 4 ? codec_.substr(0, 4) : std::string("MJPG");
  const auto fourcc = cv::VideoWriter::fourcc(codec[0], codec[1], codec[2], codec[3]);
  writer_ready_ = writer_.open(raw_video_path_, fourcc, video_fps_, frame_size, true);
  if (!writer_ready_) {
    enabled_ = false;
    std::cerr << "[recording] failed to open video writer: " << raw_video_path_ << std::endl;
  }
}

void SessionRecorder::write_frame_index(
  std::uint64_t frame_id, std::chrono::steady_clock::time_point timestamp, bool video_written,
  int recorded_frame_index)
{
  if (!frame_index_stream_.is_open()) {
    return;
  }
  frame_index_stream_ << frame_id << ',' << timestamp_to_seconds(timestamp) << ',' << video_written << ','
                      << recorded_frame_index << '\n';
  ++pending_frame_index_writes_;
  if (pending_frame_index_writes_ >= flush_interval_) {
    flush();
  }
}

}  // namespace app
}  // namespace sf2
