#ifndef SF2_CPP__VISION__YOLO_DETECTOR_HPP
#define SF2_CPP__VISION__YOLO_DETECTOR_HPP

#include <opencv2/dnn.hpp>
#include <opencv2/opencv.hpp>

#include <memory>
#include <string>
#include <vector>

#include "vision/detection_types.hpp"

namespace sf2
{
namespace vision
{

class TensorRtRunner;

class YoloDetector
{
public:
  explicit YoloDetector(
    const std::string & config_path, const std::string & enemy_color_override = "");
  ~YoloDetector();

  std::vector<Detection2D> detect(const cv::Mat & frame);
  double last_total_ms() const;
  double last_preprocess_ms() const;
  double last_forward_ms() const;
  double last_postprocess_ms() const;

private:
  enum class BackendPreference
  {
    Auto,
    OpenCv,
    OpenVino,
    TensorRt,
  };

  enum class ActiveBackend
  {
    OpenCvOnnx,
    OpenVinoIr,
    TensorRt,
  };

  struct PreparedInput
  {
    cv::Mat detect_img;
    cv::Mat blob;
    double scale = 1.0;
    int pad_x = 0;
    int pad_y = 0;
  };

  std::string model_path_;
  std::string model_bin_path_;
  std::string engine_path_;
  std::string enemy_color_;
  std::string device_;
  cv::dnn::Net net_;
  std::unique_ptr<TensorRtRunner> tensorrt_runner_;
  bool model_is_ir_ = false;
  bool prefer_fp16_target_ = false;
  bool use_roi_ = false;
  bool fallback_logged_ = false;
  bool require_tensorrt_ = false;
  cv::Rect roi_ {0, 0, -1, -1};
  cv::Point2f offset_ {0.0F, 0.0F};
  double score_threshold_ = 0.25;
  double nms_threshold_ = 0.45;
  double min_confidence_ = 0.5;
  int input_size_ = 640;
  double last_total_ms_ = 0.0;
  double last_preprocess_ms_ = 0.0;
  double last_forward_ms_ = 0.0;
  double last_postprocess_ms_ = 0.0;
  BackendPreference backend_preference_ = BackendPreference::Auto;
  ActiveBackend active_backend_ = ActiveBackend::OpenCvOnnx;

  PreparedInput prepare_input(const cv::Mat & raw_img) const;
  std::vector<Detection2D> parse_output(
    const cv::Mat & parsed, const cv::Mat & raw_img, const PreparedInput & prepared,
    bool model_is_ir) const;
  std::vector<Detection2D> parse_ir(
    double scale, const cv::Mat & output, const cv::Mat & raw_img, const cv::Mat & detect_img) const;
  std::vector<Detection2D> parse_onnx(
    double scale, int pad_x, int pad_y, const cv::Mat & output, const cv::Mat & raw_img,
    const cv::Mat & detect_img) const;

  bool try_load_tensorrt();
  void load_fallback_backend();
  void configure_opencv_backend();
  static bool probe_tensorrt_engine(const std::string & engine_path);

  static std::string resolve_model_path(const std::string & config_path, const std::string & raw_path);
  static BackendPreference parse_backend_preference(const std::string & raw_value);
  static std::string backend_to_string(ActiveBackend backend);
  static double sigmoid(double x);
  bool color_matches(int color_id) const;
};

}  // namespace vision
}  // namespace sf2

#endif  // SF2_CPP__VISION__YOLO_DETECTOR_HPP
