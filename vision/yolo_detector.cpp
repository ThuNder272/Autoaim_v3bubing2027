#include "vision/yolo_detector.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

#ifdef SF2_USE_OV_RUNTIME
#include <openvino/openvino.hpp>
#endif

#ifdef __linux__
#include <sys/wait.h>
#include <unistd.h>
#endif

#include "vision/tensorrt_runner.hpp"

namespace sf2
{
namespace vision
{
namespace
{
std::string normalize_enemy_color(std::string raw_color)
{
  std::transform(
    raw_color.begin(), raw_color.end(), raw_color.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (raw_color.empty()) {
    return raw_color;
  }
  if (raw_color == "red" || raw_color == "blue") {
    return raw_color;
  }
  throw std::invalid_argument("enemy color must be 'red' or 'blue'");
}

std::string replace_extension(const std::string & path, const std::string & ext)
{
  auto p = std::filesystem::path(path);
  p.replace_extension(ext);
  return p.string();
}

std::string label_for(int color_id, int num_id)
{
  static const std::vector<std::string> colors {"blue", "red", "extinguish", "purple"};
  static const std::vector<std::string> nums {"sentry", "one", "two", "three", "four", "five", "outpost", "base", "not_armor"};
  const std::string color = (color_id >= 0 && color_id < static_cast<int>(colors.size())) ? colors[color_id] : "unknown";
  const std::string num =
    (num_id >= 0 && num_id < static_cast<int>(nums.size())) ? nums[num_id] : "unknown";
  return color + ":" + num;
}

std::string generic_label_for(int class_id)
{
  std::ostringstream oss;
  oss << "class:" << class_id;
  return oss.str();
}

bool env_flag_enabled(const char * name)
{
  const auto * value = std::getenv(name);
  if (value == nullptr) {
    return false;
  }
  std::string normalized = value;
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return !(normalized.empty() || normalized == "0" || normalized == "false" || normalized == "off");
}

bool env_flag_disabled(const char * name)
{
  const auto * value = std::getenv(name);
  if (value == nullptr) {
    return false;
  }
  std::string normalized = value;
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return normalized == "0" || normalized == "false" || normalized == "off";
}

std::filesystem::path locate_tensorrt_probe()
{
#ifdef __linux__
  std::error_code error;
  const auto self_path = std::filesystem::read_symlink("/proc/self/exe", error);
  if (error) {
    return {};
  }
  const auto probe_path = self_path.parent_path() / "sf2_trt_probe";
  if (std::filesystem::exists(probe_path)) {
    return probe_path;
  }
#endif
  return {};
}

std::array<cv::Point2f, 4> reorder_rm4pt_corners(const std::array<cv::Point2f, 4> & corners)
{
  return {corners[0], corners[3], corners[2], corners[1]};
}
}  // namespace

YoloDetector::YoloDetector(
  const std::string & config_path, const std::string & enemy_color_override)
{
  const auto yaml = YAML::LoadFile(config_path);
  model_path_ = resolve_model_path(config_path, yaml["detector"]["model_path"].as<std::string>());
  engine_path_ = yaml["detector"]["engine_path"]
                   ? resolve_model_path(config_path, yaml["detector"]["engine_path"].as<std::string>())
                   : "";
  model_is_ir_ = std::filesystem::path(model_path_).extension() == ".xml";
  if (model_is_ir_) {
    model_bin_path_ = replace_extension(model_path_, ".bin");
  }
  backend_preference_ = parse_backend_preference(
    yaml["detector"]["backend"] ? yaml["detector"]["backend"].as<std::string>() : "auto");
  require_tensorrt_ =
    yaml["serial"] && yaml["serial"]["protocol"] &&
    yaml["serial"]["protocol"].as<std::string>() == "absolute_inertial_v3_lite_v1";
  if (require_tensorrt_ && backend_preference_ != BackendPreference::TensorRt) {
#ifdef SF2_USE_OV_RUNTIME
    std::cout << "[detector] OpenVINO runtime enabled: allowing non-TensorRT backend for V3"
              << std::endl;
#else
    throw std::runtime_error("V3-lite requires TensorRT backend");
#endif
  }
  enemy_color_ = normalize_enemy_color(
    !enemy_color_override.empty()
      ? enemy_color_override
      : (yaml["detector"]["enemy_color"] ? yaml["detector"]["enemy_color"].as<std::string>() : "blue"));
  device_ = yaml["detector"]["device"] ? yaml["detector"]["device"].as<std::string>() : "CPU";
  prefer_fp16_target_ =
    yaml["detector"]["prefer_fp16_target"] ? yaml["detector"]["prefer_fp16_target"].as<bool>() : false;
  score_threshold_ = yaml["detector"]["score_threshold"] ? yaml["detector"]["score_threshold"].as<double>() : 0.25;
  nms_threshold_ = yaml["detector"]["nms_threshold"] ? yaml["detector"]["nms_threshold"].as<double>() : 0.45;
  min_confidence_ = yaml["detector"]["min_confidence"] ? yaml["detector"]["min_confidence"].as<double>() : 0.5;
  input_size_ = yaml["detector"]["input_size"] ? yaml["detector"]["input_size"].as<int>() : 640;
  use_roi_ = yaml["detector"]["use_roi"] ? yaml["detector"]["use_roi"].as<bool>() : false;
  if (yaml["detector"]["roi"]) {
    const auto roi = yaml["detector"]["roi"];
    roi_.x = roi["x"].as<int>();
    roi_.y = roi["y"].as<int>();
    roi_.width = roi["width"].as<int>();
    roi_.height = roi["height"].as<int>();
    offset_ = cv::Point2f(static_cast<float>(roi_.x), static_cast<float>(roi_.y));
  }

  if (!try_load_tensorrt()) {
    if (require_tensorrt_) {
#ifdef SF2_USE_OV_RUNTIME
      std::cout << "[detector] TensorRT unavailable, falling back to OpenVINO/ONNX" << std::endl;
#else
      throw std::runtime_error("V3 requires TensorRT engine: " + engine_path_);
#endif
    }
    load_fallback_backend();
  }
  std::cout << "[detector] enemy color filter=" << enemy_color_ << std::endl;
}

YoloDetector::~YoloDetector() = default;

std::vector<Detection2D> YoloDetector::detect(const cv::Mat & raw_img)
{
  const auto total_start = std::chrono::steady_clock::now();
  const auto preprocess_start = total_start;
  if (raw_img.empty()) {
    last_total_ms_ = 0.0;
    last_preprocess_ms_ = 0.0;
    last_forward_ms_ = 0.0;
    last_postprocess_ms_ = 0.0;
    return {};
  }

  const auto prepared = prepare_input(raw_img);
  const auto forward_start = std::chrono::steady_clock::now();
  last_preprocess_ms_ = std::chrono::duration<double, std::milli>(forward_start - preprocess_start).count();
  cv::Mat output;
  bool parsed_as_ir = model_is_ir_;

  try {
    if (active_backend_ == ActiveBackend::TensorRt) {
      output = tensorrt_runner_->infer(prepared.blob);
      parsed_as_ir = false;
#ifdef SF2_USE_OV_RUNTIME
    } else if (active_backend_ == ActiveBackend::OpenVinoRt) {
      output = ov_infer_u8(prepared.input_u8);
      parsed_as_ir = model_is_ir_;
#endif
    } else {
      net_.setInput(prepared.blob);
      output = net_.forward();
      parsed_as_ir = active_backend_ == ActiveBackend::OpenVinoIr;
    }
  } catch (const std::exception & e) {
    if (require_tensorrt_) {
      throw;
    }
    if (active_backend_ == ActiveBackend::TensorRt && !engine_path_.empty()) {
      if (!fallback_logged_) {
        std::cerr << "[detector] TensorRT inference failed, falling back to model_path: " << e.what() << std::endl;
        fallback_logged_ = true;
      }
      tensorrt_runner_.reset();
      load_fallback_backend();
      net_.setInput(prepared.blob);
      output = net_.forward();
      parsed_as_ir = active_backend_ == ActiveBackend::OpenVinoIr;
    } else {
      throw;
    }
  }
  const auto postprocess_start = std::chrono::steady_clock::now();
  last_forward_ms_ = std::chrono::duration<double, std::milli>(postprocess_start - forward_start).count();
  const auto result = parse_output(output, raw_img, prepared, parsed_as_ir);
  const auto total_end = std::chrono::steady_clock::now();
  last_postprocess_ms_ = std::chrono::duration<double, std::milli>(total_end - postprocess_start).count();
  last_total_ms_ = std::chrono::duration<double, std::milli>(total_end - total_start).count();
  return result;
}

double YoloDetector::last_total_ms() const { return last_total_ms_; }
double YoloDetector::last_preprocess_ms() const { return last_preprocess_ms_; }
double YoloDetector::last_forward_ms() const { return last_forward_ms_; }
double YoloDetector::last_postprocess_ms() const { return last_postprocess_ms_; }

YoloDetector::PreparedInput YoloDetector::prepare_input(const cv::Mat & raw_img) const
{
  PreparedInput prepared;
  if (use_roi_) {
    cv::Rect actual_roi = roi_;
    if (actual_roi.width == -1) {
      actual_roi.width = raw_img.cols;
    }
    if (actual_roi.height == -1) {
      actual_roi.height = raw_img.rows;
    }
    actual_roi &= cv::Rect(0, 0, raw_img.cols, raw_img.rows);
    if (actual_roi.width <= 0 || actual_roi.height <= 0) {
      return prepared;
    }
    prepared.detect_img = raw_img(actual_roi);
  } else {
    prepared.detect_img = raw_img;
  }

  const auto x_scale = static_cast<double>(input_size_) / prepared.detect_img.rows;
  const auto y_scale = static_cast<double>(input_size_) / prepared.detect_img.cols;
  prepared.scale = std::min(x_scale, y_scale);
  const auto h = static_cast<int>(prepared.detect_img.rows * prepared.scale);
  const auto w = static_cast<int>(prepared.detect_img.cols * prepared.scale);

  cv::Mat input;
  if (model_is_ir_) {
    input = cv::Mat(input_size_, input_size_, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::resize(prepared.detect_img, input(cv::Rect(0, 0, w, h)), cv::Size(w, h));
  } else {
    input = cv::Mat(input_size_, input_size_, CV_8UC3, cv::Scalar(114, 114, 114));
    prepared.pad_x = std::max(0, (input_size_ - w) / 2);
    prepared.pad_y = std::max(0, (input_size_ - h) / 2);
    cv::Mat resized;
    cv::resize(prepared.detect_img, resized, cv::Size(w, h));
    resized.copyTo(input(cv::Rect(prepared.pad_x, prepared.pad_y, w, h)));
  }
  if (active_backend_ == ActiveBackend::OpenVinoRt) {
    prepared.input_u8 = input.isContinuous() ? input : input.clone();
  } else {
    prepared.blob = cv::dnn::blobFromImage(
      input, 1.0 / 255.0, cv::Size(input_size_, input_size_), cv::Scalar(), true, false);
  }
  return prepared;
}

std::vector<Detection2D> YoloDetector::parse_output(
  const cv::Mat & output, const cv::Mat & raw_img, const PreparedInput & prepared, bool parsed_as_ir) const
{
  if (output.empty()) {
    return {};
  }
  cv::Mat parsed;
  if (output.dims == 3 && output.size[1] > 0 && output.size[2] > 0) {
    parsed = cv::Mat(output.size[1], output.size[2], CV_32F, const_cast<uchar *>(output.ptr<uchar>()));
  } else if (output.dims == 2 && output.rows > 0 && output.cols > 0) {
    parsed = output;
  } else {
    return {};
  }
  if (parsed_as_ir) {
    return parse_ir(prepared.scale, parsed, raw_img, prepared.detect_img);
  }
  return parse_onnx(prepared.scale, prepared.pad_x, prepared.pad_y, parsed, raw_img, prepared.detect_img);
}

bool YoloDetector::try_load_tensorrt()
{
  if (backend_preference_ != BackendPreference::Auto && backend_preference_ != BackendPreference::TensorRt) {
    return false;
  }
  if (engine_path_.empty()) {
    std::cerr << "[detector] TensorRT backend requested but engine_path is empty" << std::endl;
    return false;
  }
  if (!std::filesystem::exists(engine_path_)) {
    std::cerr << "[detector] TensorRT engine not found at " << engine_path_ << std::endl;
    return false;
  }
  if (!probe_tensorrt_engine(engine_path_)) {
    return false;
  }
  try {
    tensorrt_runner_ = std::make_unique<TensorRtRunner>(engine_path_);
    if (tensorrt_runner_->input_width() > 0 && tensorrt_runner_->input_height() > 0 &&
        (tensorrt_runner_->input_width() != input_size_ || tensorrt_runner_->input_height() != input_size_)) {
      input_size_ = std::max(tensorrt_runner_->input_width(), tensorrt_runner_->input_height());
      std::cerr << "[detector] TensorRT engine input size differs from config, using "
                << tensorrt_runner_->input_width() << "x" << tensorrt_runner_->input_height() << std::endl;
    }
    active_backend_ = ActiveBackend::TensorRt;
    model_is_ir_ = false;
    std::cout << "[detector] loaded " << engine_path_ << " backend=" << backend_to_string(active_backend_) << std::endl;
    return true;
  } catch (const std::exception & e) {
    std::cerr << "[detector] failed to load TensorRT engine " << engine_path_ << ": " << e.what() << std::endl;
    tensorrt_runner_.reset();
    return false;
  }
}

bool YoloDetector::probe_tensorrt_engine(const std::string & engine_path)
{
  if (env_flag_enabled("SF2_SKIP_TRT_PREFLIGHT")) {
    return true;
  }

#ifdef __linux__
  const auto probe_path = locate_tensorrt_probe();
  if (probe_path.empty()) {
    std::cerr << "[detector] TensorRT probe binary not found" << std::endl;
    return false;
  }

  const auto probe_path_str = probe_path.string();
  const pid_t child = fork();
  if (child < 0) {
    std::cerr << "[detector] failed to fork TensorRT probe" << std::endl;
    return false;
  }
  if (child == 0) {
    execl(probe_path_str.c_str(), probe_path_str.c_str(), engine_path.c_str(), static_cast<char *>(nullptr));
    _exit(127);
  }

  int status = 0;
  if (waitpid(child, &status, 0) < 0) {
    std::cerr << "[detector] failed to wait for TensorRT probe" << std::endl;
    return false;
  }
  if (WIFEXITED(status) && WEXITSTATUS(status) == 0) {
    return true;
  }
  if (WIFSIGNALED(status)) {
    std::cerr << "[detector] TensorRT probe crashed with signal " << WTERMSIG(status)
              << std::endl;
  } else {
    std::cerr << "[detector] TensorRT probe failed with exit code "
              << (WIFEXITED(status) ? WEXITSTATUS(status) : -1)
              << std::endl;
  }
  return false;
#else
  (void)engine_path;
  return true;
#endif
}

#ifdef SF2_USE_OV_RUNTIME
struct YoloDetector::OvRunner
{
  static constexpr int kAsyncSlots = 2;
  struct Slot
  {
    ov::InferRequest request;
    cv::Mat input_u8;
  };

  ov::Core core;
  std::shared_ptr<ov::Model> model;
  ov::CompiledModel compiled;
  ov::InferRequest sync_request;
  std::array<Slot, kAsyncSlots> slots;

  OvRunner(const std::string & model_path, int input_size, const std::string & device, bool async_mode)
  {
    const std::string cache_path =
      std::filesystem::exists("/ws") ? "/ws/.ov_cache" : "/tmp/sf2_ov_cache";
    std::error_code ec;
    std::filesystem::create_directories(cache_path, ec);
    core.set_property(ov::cache_dir(cache_path));

    model = core.read_model(model_path);
    model->reshape(std::map<size_t, ov::PartialShape>{{0, ov::PartialShape{
      1, 3, static_cast<ov::Dimension::value_type>(input_size),
      static_cast<ov::Dimension::value_type>(input_size)}}});

    ov::preprocess::PrePostProcessor ppp(model);
    auto & in = ppp.input();
    in.tensor()
      .set_element_type(ov::element::u8)
      .set_shape({1, static_cast<size_t>(input_size), static_cast<size_t>(input_size), 3})
      .set_layout("NHWC")
      .set_color_format(ov::preprocess::ColorFormat::BGR);
    in.model().set_layout("NCHW");
    in.preprocess()
      .convert_element_type(ov::element::f32)
      .convert_color(ov::preprocess::ColorFormat::RGB)
      .scale(255.0f);
    model = ppp.build();

    ov::AnyMap props{
      ov::hint::performance_mode(
        async_mode ? ov::hint::PerformanceMode::THROUGHPUT : ov::hint::PerformanceMode::LATENCY)
    };
    if (device.rfind("GPU", 0) == 0) {
      props.emplace(ov::hint::inference_precision(ov::element::f16));
    }
    compiled = core.compile_model(model, device, props);
    sync_request = compiled.create_infer_request();
    for (auto & slot : slots) {
      slot.request = compiled.create_infer_request();
    }
  }
};

bool YoloDetector::try_load_openvino_runtime()
{
  if (backend_preference_ == BackendPreference::OpenCv) {
    return false;
  }
  const char * env_dev = std::getenv("SF2_OV_DEVICE");
  std::string device = env_dev ? std::string(env_dev) : device_;
  if (device == "AUTO" || device.empty()) {
    device = "GPU";
  }
  const bool async_mode = !env_flag_disabled("SF2_OV_ASYNC");
  try {
    ov_runner_ = std::make_unique<OvRunner>(model_path_, input_size_, device, async_mode);
    active_backend_ = ActiveBackend::OpenVinoRt;
    async_enabled_ = async_mode;
    next_async_slot_ = 0;
    std::cout << "[detector] loaded " << model_path_
              << " backend=openvino-rt device=" << device
              << " async=" << (async_enabled_ ? "on" : "off")
              << std::endl;
    return true;
  } catch (const std::exception & e) {
    std::cerr << "[detector] OpenVINO runtime init failed on " << device << ": " << e.what()
              << ", trying other backends" << std::endl;
    ov_runner_.reset();
    async_enabled_ = false;
    return false;
  }
}

cv::Mat YoloDetector::ov_infer_u8(const cv::Mat & input_u8)
{
  const ov::Shape input_shape{
    1, static_cast<size_t>(input_u8.rows), static_cast<size_t>(input_u8.cols), 3};
  ov::Tensor input_tensor(ov::element::u8, input_shape, input_u8.data);
  auto & request = ov_runner_->sync_request;
  request.set_input_tensor(input_tensor);
  request.infer();
  const ov::Tensor output_tensor = request.get_output_tensor();
  const ov::Shape out_shape = output_tensor.get_shape();
  const auto * data = output_tensor.data<float>();
  const int last = static_cast<int>(out_shape.back());
  const int rows = static_cast<int>(ov::shape_size(out_shape) / out_shape.back());
  return cv::Mat(rows, last, CV_32F, const_cast<float *>(data)).clone();
}
#else
bool YoloDetector::try_load_openvino_runtime()
{
  return false;
}
#endif

bool YoloDetector::supports_async() const
{
#ifdef SF2_USE_OV_RUNTIME
  return active_backend_ == ActiveBackend::OpenVinoRt && ov_runner_ != nullptr && async_enabled_;
#else
  return false;
#endif
}

YoloDetector::AsyncTicket YoloDetector::submit_async(const cv::Mat & raw_img)
{
  AsyncTicket ticket;
#ifdef SF2_USE_OV_RUNTIME
  if (!supports_async() || raw_img.empty()) {
    return ticket;
  }
  const auto preprocess_start = std::chrono::steady_clock::now();
  const auto prepared = prepare_input(raw_img);
  if (prepared.input_u8.empty()) {
    return ticket;
  }
  const int slot_idx = next_async_slot_;
  next_async_slot_ = (next_async_slot_ + 1) % OvRunner::kAsyncSlots;
  auto & slot = ov_runner_->slots[static_cast<size_t>(slot_idx)];
  slot.input_u8 = prepared.input_u8;
  const ov::Shape input_shape{
    1, static_cast<size_t>(slot.input_u8.rows), static_cast<size_t>(slot.input_u8.cols), 3};
  ov::Tensor input_tensor(ov::element::u8, input_shape, slot.input_u8.data);
  slot.request.set_input_tensor(input_tensor);
  const auto submit_time = std::chrono::steady_clock::now();
  slot.request.start_async();

  ticket.valid = true;
  ticket.slot = slot_idx;
  ticket.raw_img = raw_img;
  ticket.scale = prepared.scale;
  ticket.pad_x = prepared.pad_x;
  ticket.pad_y = prepared.pad_y;
  ticket.detect_img = prepared.detect_img;
  ticket.preprocess_ms =
    std::chrono::duration<double, std::milli>(submit_time - preprocess_start).count();
  ticket.submit_time = submit_time;
#else
  (void)raw_img;
#endif
  return ticket;
}

std::vector<Detection2D> YoloDetector::wait_async(const AsyncTicket & ticket)
{
#ifdef SF2_USE_OV_RUNTIME
  if (!ticket.valid || !supports_async() || ticket.slot < 0 ||
      ticket.slot >= OvRunner::kAsyncSlots)
  {
    last_total_ms_ = 0.0;
    last_preprocess_ms_ = 0.0;
    last_forward_ms_ = 0.0;
    last_postprocess_ms_ = 0.0;
    return {};
  }
  auto & slot = ov_runner_->slots[static_cast<size_t>(ticket.slot)];
  slot.request.wait();
  const auto postprocess_start = std::chrono::steady_clock::now();
  last_preprocess_ms_ = ticket.preprocess_ms;
  last_forward_ms_ =
    std::chrono::duration<double, std::milli>(postprocess_start - ticket.submit_time).count();

  const ov::Tensor output_tensor = slot.request.get_output_tensor();
  const ov::Shape out_shape = output_tensor.get_shape();
  const auto * data = output_tensor.data<float>();
  const int last = static_cast<int>(out_shape.back());
  const int rows = static_cast<int>(ov::shape_size(out_shape) / out_shape.back());
  const cv::Mat output = cv::Mat(rows, last, CV_32F, const_cast<float *>(data)).clone();

  PreparedInput prepared;
  prepared.detect_img = ticket.detect_img;
  prepared.scale = ticket.scale;
  prepared.pad_x = ticket.pad_x;
  prepared.pad_y = ticket.pad_y;
  const auto result = parse_output(output, ticket.raw_img, prepared, model_is_ir_);
  const auto total_end = std::chrono::steady_clock::now();
  last_postprocess_ms_ =
    std::chrono::duration<double, std::milli>(total_end - postprocess_start).count();
  last_total_ms_ = last_preprocess_ms_ + last_forward_ms_ + last_postprocess_ms_;
  return result;
#else
  (void)ticket;
  return {};
#endif
}

void YoloDetector::load_fallback_backend()
{
  if (try_load_openvino_runtime()) {
    return;
  }
  if (backend_preference_ == BackendPreference::OpenVino || model_is_ir_) {
    net_ = cv::dnn::readNetFromModelOptimizer(model_path_, model_bin_path_);
    active_backend_ = ActiveBackend::OpenVinoIr;
    model_is_ir_ = true;
  } else {
    net_ = cv::dnn::readNet(model_path_);
    active_backend_ = ActiveBackend::OpenCvOnnx;
    model_is_ir_ = false;
    configure_opencv_backend();
  }
  std::cout << "[detector] loaded " << model_path_ << " backend=" << backend_to_string(active_backend_) << std::endl;
}

void YoloDetector::configure_opencv_backend()
{
  if (device_ == "CPU") {
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
#if defined(CV_VERSION_MAJOR) && ((CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 10))
    net_.setPreferableTarget(
      prefer_fp16_target_ ? cv::dnn::DNN_TARGET_CPU_FP16 : cv::dnn::DNN_TARGET_CPU);
#else
    if (prefer_fp16_target_) {
      std::cerr << "[detector] OpenCV CPU FP16 target unsupported in this OpenCV version, falling back to CPU"
                << std::endl;
    }
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
#endif
  }
}

std::vector<Detection2D> YoloDetector::parse_ir(
  double scale, const cv::Mat & output, const cv::Mat & raw_img, const cv::Mat &) const
{
  std::vector<int> color_ids;
  std::vector<int> num_ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<std::array<cv::Point2f, 4>> corners;

  for (int r = 0; r < output.rows; ++r) {
    const double score = sigmoid(output.at<float>(r, 8));
    if (score < score_threshold_) {
      continue;
    }

    cv::Mat color_scores = output.row(r).colRange(9, 13);
    cv::Mat classes_scores = output.row(r).colRange(13, 22);
    cv::Point class_id;
    cv::Point color_id;
    double score_color = 0.0;
    double score_num = 0.0;
    cv::minMaxLoc(classes_scores, nullptr, &score_num, nullptr, &class_id);
    cv::minMaxLoc(color_scores, nullptr, &score_color, nullptr, &color_id);
    if (!color_matches(color_id.x)) {
      continue;
    }

    std::array<cv::Point2f, 4> armor_corners {
      cv::Point2f(output.at<float>(r, 0) / scale, output.at<float>(r, 1) / scale),
      cv::Point2f(output.at<float>(r, 6) / scale, output.at<float>(r, 7) / scale),
      cv::Point2f(output.at<float>(r, 4) / scale, output.at<float>(r, 5) / scale),
      cv::Point2f(output.at<float>(r, 2) / scale, output.at<float>(r, 3) / scale),
    };

    float min_x = armor_corners[0].x;
    float max_x = armor_corners[0].x;
    float min_y = armor_corners[0].y;
    float max_y = armor_corners[0].y;
    for (size_t i = 1; i < armor_corners.size(); ++i) {
      min_x = std::min(min_x, armor_corners[i].x);
      max_x = std::max(max_x, armor_corners[i].x);
      min_y = std::min(min_y, armor_corners[i].y);
      max_y = std::max(max_y, armor_corners[i].y);
    }

    color_ids.emplace_back(color_id.x);
    num_ids.emplace_back(class_id.x);
    confidences.emplace_back(static_cast<float>(score));
    boxes.emplace_back(
      static_cast<int>(std::round(min_x)),
      static_cast<int>(std::round(min_y)),
      std::max(1, static_cast<int>(std::round(max_x - min_x))),
      std::max(1, static_cast<int>(std::round(max_y - min_y))));
    corners.emplace_back(armor_corners);
  }

  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);

  std::vector<Detection2D> result;
  result.reserve(indices.size());
  for (int index : indices) {
    if (confidences[index] < min_confidence_) {
      continue;
    }
    Detection2D det;
    det.bbox = boxes[index];
    det.confidence = confidences[index];
    det.quad_confidence = confidences[index];
    det.corners = corners[index];
    det.has_corners = true;
    det.color_id = color_ids[index];
    det.num_id = num_ids[index];
    det.label = label_for(det.color_id, det.num_id);
    if (use_roi_) {
      det.bbox.x += static_cast<int>(offset_.x);
      det.bbox.y += static_cast<int>(offset_.y);
      for (auto & point : det.corners) {
        point += offset_;
      }
    }
    det.bbox &= cv::Rect(0, 0, raw_img.cols, raw_img.rows);
    result.emplace_back(det);
  }

  std::sort(
    result.begin(), result.end(),
    [](const Detection2D & lhs, const Detection2D & rhs) { return lhs.confidence > rhs.confidence; });
  return result;
}

std::vector<Detection2D> YoloDetector::parse_onnx(
  double scale, int pad_x, int pad_y, const cv::Mat & output, const cv::Mat & raw_img,
  const cv::Mat &) const
{
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<int> class_ids;
  std::vector<std::array<cv::Point2f, 4>> corners;
  confidences.reserve(128);
  boxes.reserve(128);
  class_ids.reserve(128);
  corners.reserve(128);
  const int class_count = output.cols >= 14 ? output.cols - 13 : 0;

  if (output.cols >= 14) {
    const int class_offset = 13;
    const float conf_threshold = static_cast<float>(score_threshold_);
    const float inv_scale = 1.0F / static_cast<float>(scale);
    const float pad_x_f = static_cast<float>(pad_x);
    const float pad_y_f = static_cast<float>(pad_y);
    for (int r = 0; r < output.rows; ++r) {
      const float * row = output.ptr<float>(r);
      const float objectness = row[4];
      if (objectness < conf_threshold) {
        continue;
      }

      int best_class_id = 0;
      float best_class_score = row[class_offset];
      for (int col = class_offset + 1; col < output.cols; ++col) {
        if (row[col] > best_class_score) {
          best_class_score = row[col];
          best_class_id = col - class_offset;
        }
      }

      const float confidence = objectness * best_class_score;
      if (confidence < conf_threshold) {
        continue;
      }

      if (class_count == 36) {
        const int color_id = std::clamp(best_class_id / 9, 0, 3);
        if (!color_matches(color_id)) {
          continue;
        }
      }

      const float cx = (row[0] - pad_x_f) * inv_scale;
      const float cy = (row[1] - pad_y_f) * inv_scale;
      const float width = row[2] * inv_scale;
      const float height = row[3] * inv_scale;
      const int x = static_cast<int>(std::round(cx - width * 0.5F));
      const int y = static_cast<int>(std::round(cy - height * 0.5F));
      const int w = std::max(1, static_cast<int>(std::round(width)));
      const int h = std::max(1, static_cast<int>(std::round(height)));

      std::array<cv::Point2f, 4> raw_corners {
        cv::Point2f(
          (row[5] - pad_x_f) * inv_scale,
          (row[6] - pad_y_f) * inv_scale),
        cv::Point2f(
          (row[7] - pad_x_f) * inv_scale,
          (row[8] - pad_y_f) * inv_scale),
        cv::Point2f(
          (row[9] - pad_x_f) * inv_scale,
          (row[10] - pad_y_f) * inv_scale),
        cv::Point2f(
          (row[11] - pad_x_f) * inv_scale,
          (row[12] - pad_y_f) * inv_scale),
      };

      boxes.emplace_back(x, y, w, h);
      confidences.emplace_back(confidence);
      class_ids.emplace_back(best_class_id);
      corners.emplace_back(reorder_rm4pt_corners(raw_corners));
    }
  } else {
    const float conf_threshold = static_cast<float>(score_threshold_);
    const float inv_scale = 1.0F / static_cast<float>(scale);
    const float pad_x_f = static_cast<float>(pad_x);
    const float pad_y_f = static_cast<float>(pad_y);
    for (int r = 0; r < output.rows; ++r) {
      const float * row = output.ptr<float>(r);
      const float confidence = row[4];
      if (confidence < conf_threshold) {
        continue;
      }

      const float cx = (row[0] - pad_x_f) * inv_scale;
      const float cy = (row[1] - pad_y_f) * inv_scale;
      const float width = row[2] * inv_scale;
      const float height = row[3] * inv_scale;
      const int x = static_cast<int>(std::round(cx - width * 0.5F));
      const int y = static_cast<int>(std::round(cy - height * 0.5F));
      const int w = std::max(1, static_cast<int>(std::round(width)));
      const int h = std::max(1, static_cast<int>(std::round(height)));

      boxes.emplace_back(x, y, w, h);
      confidences.emplace_back(confidence);
      class_ids.emplace_back(static_cast<int>(std::round(row[5])));
    }
  }

  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);

  std::vector<Detection2D> result;
  result.reserve(indices.size());
  for (int index : indices) {
    if (confidences[index] < min_confidence_) {
      continue;
    }
    Detection2D det;
    det.bbox = boxes[index];
    det.confidence = confidences[index];
    det.quad_confidence = confidences[index];
    if (output.cols >= 14 && class_count == 36) {
      det.color_id = std::clamp(class_ids[index] / 9, 0, 3);
      det.num_id = ((class_ids[index] % 9) + 9) % 9;
      det.label = label_for(det.color_id, det.num_id);
    } else {
      det.num_id = class_ids[index];
      det.label = generic_label_for(det.num_id);
    }
    if (!corners.empty()) {
      det.corners = corners[index];
      det.has_corners = true;
    }
    if (use_roi_) {
      det.bbox.x += static_cast<int>(offset_.x);
      det.bbox.y += static_cast<int>(offset_.y);
      if (det.has_corners) {
        for (auto & point : det.corners) {
          point += offset_;
        }
      }
    }
    det.bbox &= cv::Rect(0, 0, raw_img.cols, raw_img.rows);
    if (det.bbox.width <= 0 || det.bbox.height <= 0) {
      continue;
    }
    result.emplace_back(det);
  }

  std::sort(
    result.begin(), result.end(),
    [](const Detection2D & lhs, const Detection2D & rhs) { return lhs.confidence > rhs.confidence; });
  return result;
}

std::string YoloDetector::resolve_model_path(const std::string & config_path, const std::string & raw_path)
{
  auto model_path = std::filesystem::path(raw_path);
  if (model_path.is_relative()) {
    model_path = std::filesystem::path(config_path).parent_path() / model_path;
  }
  return model_path.lexically_normal().string();
}

YoloDetector::BackendPreference YoloDetector::parse_backend_preference(const std::string & raw_value)
{
  if (raw_value == "opencv") {
    return BackendPreference::OpenCv;
  }
  if (raw_value == "openvino") {
    return BackendPreference::OpenVino;
  }
  if (raw_value == "tensorrt") {
    return BackendPreference::TensorRt;
  }
  return BackendPreference::Auto;
}

std::string YoloDetector::backend_to_string(ActiveBackend backend)
{
  switch (backend) {
    case ActiveBackend::OpenCvOnnx:
      return "opencv";
    case ActiveBackend::OpenVinoIr:
      return "openvino";
    case ActiveBackend::TensorRt:
      return "tensorrt";
    case ActiveBackend::OpenVinoRt:
      return "openvino-rt";
  }
  return "unknown";
}

double YoloDetector::sigmoid(double x)
{
  if (x > 0.0) {
    return 1.0 / (1.0 + std::exp(-x));
  }
  const auto exp_x = std::exp(x);
  return exp_x / (1.0 + exp_x);
}

bool YoloDetector::color_matches(int color_id) const
{
  if (enemy_color_ == "blue") {
    return color_id == 0;
  }
  if (enemy_color_ == "red") {
    return color_id == 1;
  }
  return true;
}

}  // namespace vision
}  // namespace sf2
