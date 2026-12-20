#ifndef SF2_CPP__IO__DAHENG_CAMERA_HPP
#define SF2_CPP__IO__DAHENG_CAMERA_HPP

#include <chrono>
#include <memory>
#include <string>

#include <opencv2/opencv.hpp>

namespace sf2
{
namespace io
{

class DahengCamera
{
public:
  explicit DahengCamera(const std::string & config_path);
  ~DahengCamera();

  bool read(cv::Mat & image, std::chrono::steady_clock::time_point & timestamp);
  bool using_galaxy() const;
  bool using_fallback() const;
  bool opened_from_file() const;

private:
  class Impl;

  std::string config_path_;
  std::string driver_;
  std::string source_path_;
  std::string daheng_config_path_;
  std::string daheng_sn_;
  bool allow_opencv_fallback_ = true;
  int opencv_camera_id_ = 0;
  int image_width_ = 640;
  int image_height_ = 640;
  int frame_rate_ = 0;
  double exposure_us_ = 9000.0;
  double gain_ = 10.0;
  int offset_x_ = -1;
  int offset_y_ = -1;
  // 主机收帧时刻回拨量(ms):read 打的是收帧时刻而非曝光时刻,云台转动时
  // 配帧姿态系统性超前 ω·lag,观测方位被拖向转动方向(目标"越追越跑")
  int frame_exposure_lag_ms_ = 0;
  bool opened_from_file_ = false;
  bool using_fallback_ = true;
  std::chrono::steady_clock::time_point file_time_origin_ = std::chrono::steady_clock::time_point::min();
  double file_time_offset_s_ = 0.0;
  double file_frame_interval_s_ = 1.0 / 30.0;
  double last_file_media_time_s_ = 0.0;
  // 离线回放按媒体时间实时配速:保证帧时间戳跟随墙钟,否则推理快于
  // 视频帧率时媒体时间落后 now,v3 流水线按 200ms 新鲜度门槛全部丢帧
  bool file_realtime_pace_ = true;

  cv::VideoCapture capture_;
  std::unique_ptr<Impl> impl_;

  bool open_opencv_capture();
  bool open_daheng_capture();
  bool open_hikrobot_capture();
  std::chrono::steady_clock::time_point compute_file_timestamp();
  void reset_file_time_origin_if_needed();
  void pace_file_replay(const std::chrono::steady_clock::time_point & media_timestamp);
};

}  // namespace io
}  // namespace sf2

#endif  // SF2_CPP__IO__DAHENG_CAMERA_HPP
