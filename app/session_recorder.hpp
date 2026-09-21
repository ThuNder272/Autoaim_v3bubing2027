#ifndef SF2_CPP__APP__SESSION_RECORDER_HPP
#define SF2_CPP__APP__SESSION_RECORDER_HPP

#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>

#include <opencv2/opencv.hpp>

namespace sf2
{
namespace app
{

class SessionRecorder
{
public:
  explicit SessionRecorder(const std::string & config_path);
  ~SessionRecorder();

  bool enabled() const;
  void write_frame(
    std::uint64_t frame_id, std::chrono::steady_clock::time_point timestamp, const cv::Mat & frame);
  void flush();

private:
  bool enabled_ = false;
  bool limit_reached_ = false;
  bool writer_ready_ = false;
  int frame_stride_ = 1;
  int flush_interval_ = 30;
  int pending_frame_index_writes_ = 0;
  int recorded_frame_index_ = 0;
  double max_duration_s_ = 20.0;
  double video_fps_ = 60.0;
  std::uint64_t observed_frames_ = 0;
  std::string output_dir_;
  std::string raw_video_path_;
  std::string frame_index_path_;
  std::string codec_ = "MJPG";
  std::ofstream frame_index_stream_;
  cv::VideoWriter writer_;
  std::chrono::steady_clock::time_point first_timestamp_ = std::chrono::steady_clock::time_point::min();

  static std::string resolve_path(const std::string & config_path, const std::string & raw_path);
  static double timestamp_to_seconds(std::chrono::steady_clock::time_point timestamp);
  void open_writer(const cv::Size & frame_size);
  void write_frame_index(
    std::uint64_t frame_id, std::chrono::steady_clock::time_point timestamp, bool video_written,
    int recorded_frame_index);
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__SESSION_RECORDER_HPP
