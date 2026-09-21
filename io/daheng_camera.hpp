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
  bool opened_from_file_ = false;
  bool using_fallback_ = true;
  std::chrono::steady_clock::time_point file_time_origin_ = std::chrono::steady_clock::time_point::min();
  double file_time_offset_s_ = 0.0;
  double file_frame_interval_s_ = 1.0 / 30.0;
  double last_file_media_time_s_ = 0.0;

  cv::VideoCapture capture_;
  std::unique_ptr<Impl> impl_;

  bool open_opencv_capture();
  bool open_daheng_capture();
  std::chrono::steady_clock::time_point compute_file_timestamp();
};

}  // namespace io
}  // namespace sf2

#endif  // SF2_CPP__IO__DAHENG_CAMERA_HPP
