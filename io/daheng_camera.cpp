#include "io/daheng_camera.hpp"

#include <algorithm>
#include <yaml-cpp/yaml.h>

#ifdef SF2_HAVE_GALAXY
#include "DxImageProc.h"
#include "GXDef.h"
#include "GxIAPI.h"
#include "GxIAPILegacy.h"
#endif

#ifdef SF2_HAVE_HIKROBOT
#include "MvCameraControl.h"
#endif

#include <filesystem>
#include <cmath>
#include <fstream>
#include <limits>
#include <iostream>
#include <memory>
#include <optional>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace sf2
{
namespace io
{
namespace
{
#ifdef SF2_HAVE_GALAXY
std::string gx_error_string(GX_STATUS status)
{
  size_t size = 0;
  auto query_status = GXGetLastError(&status, nullptr, &size);
  if (query_status != GX_STATUS_SUCCESS || size == 0) {
    return "Galaxy error";
  }

  std::string message(size, '\0');
  query_status = GXGetLastError(&status, message.data(), &size);
  if (query_status != GX_STATUS_SUCCESS) {
    return "Galaxy error";
  }

  while (!message.empty() && (message.back() == '\0' || message.back() == '\n')) {
    message.pop_back();
  }
  return message;
}

std::string gx_trimmed_field(const char * value, size_t size)
{
  if (value == nullptr || size == 0) {
    return {};
  }
  size_t length = 0;
  while (length < size && value[length] != '\0') {
    ++length;
  }
  return std::string(value, length);
}

bool gx_field_matches(const std::string & expected, const std::string & actual)
{
  return !expected.empty() && !actual.empty() && (
    expected == actual || expected.find(actual) != std::string::npos || actual.find(expected) != std::string::npos);
}

std::optional<uint32_t> find_daheng_device_index(const std::string & requested_id, uint32_t device_count)
{
  if (device_count == 0) {
    return std::nullopt;
  }

  std::vector<GX_DEVICE_BASE_INFO> infos(device_count);
  size_t buffer_size = infos.size() * sizeof(GX_DEVICE_BASE_INFO);
  const auto status = GXGetAllDeviceBaseInfo(infos.data(), &buffer_size);
  if (status != GX_STATUS_SUCCESS) {
    std::cerr << "[camera] GXGetAllDeviceBaseInfo failed: " << gx_error_string(status) << std::endl;
    return std::nullopt;
  }

  for (uint32_t i = 0; i < device_count; ++i) {
    const auto & info = infos[i];
    const auto model = gx_trimmed_field(info.szModelName, sizeof(info.szModelName));
    const auto serial = gx_trimmed_field(info.szSN, sizeof(info.szSN));
    const auto display = gx_trimmed_field(info.szDisplayName, sizeof(info.szDisplayName));
    const auto device_id = gx_trimmed_field(info.szDeviceID, sizeof(info.szDeviceID));
    const auto user_id = gx_trimmed_field(info.szUserID, sizeof(info.szUserID));
    std::cout << "[camera] enumerated Daheng[" << (i + 1) << "] model=" << model
              << " sn=" << serial << " display=" << display << std::endl;
    if (
      gx_field_matches(requested_id, serial) || gx_field_matches(requested_id, display) ||
      gx_field_matches(requested_id, device_id) || gx_field_matches(requested_id, user_id))
    {
      return i + 1;
    }
  }
  return std::nullopt;
}
#endif

std::string resolve_path(const std::string & config_path, const std::string & raw_path)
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

std::optional<std::filesystem::path> galaxy_log_path_from_properties()
{
  constexpr auto kGalaxyLogConfigPath = "/etc/Galaxy/cfg/log4cplus.properties";
  std::ifstream stream(kGalaxyLogConfigPath);
  if (!stream.is_open()) {
    return std::nullopt;
  }

  std::string line;
  while (std::getline(stream, line)) {
    constexpr auto kLogPrefix = "log4cplus.appender.SHARED_FILE.File=";
    if (line.rfind(kLogPrefix, 0) != 0) {
      continue;
    }
    const auto raw_path = line.substr(std::char_traits<char>::length(kLogPrefix));
    if (raw_path.empty()) {
      return std::nullopt;
    }
    return std::filesystem::path(raw_path);
  }
  return std::nullopt;
}

void warn_if_galaxy_log_path_unwritable()
{
  const auto log_path = galaxy_log_path_from_properties();
  if (!log_path.has_value()) {
    return;
  }

  std::error_code error;
  const auto parent = log_path->parent_path();
  const auto status = std::filesystem::status(parent, error);
  if (error || !std::filesystem::exists(status)) {
    std::cerr << "[camera] Galaxy SDK log directory is missing: " << parent
              << " (configured in /etc/Galaxy/cfg/log4cplus.properties)" << std::endl;
    return;
  }

  const auto perms = status.permissions();
  const bool any_write =
    (perms & std::filesystem::perms::owner_write) != std::filesystem::perms::none ||
    (perms & std::filesystem::perms::group_write) != std::filesystem::perms::none ||
    (perms & std::filesystem::perms::others_write) != std::filesystem::perms::none;
  if (!any_write) {
    std::cerr << "[camera] Galaxy SDK log file may be unwritable: " << log_path->string()
              << ". Check /etc/Galaxy/cfg/log4cplus.properties." << std::endl;
  }
}
}  // namespace

class DahengCamera::Impl
{
public:
#ifdef SF2_HAVE_GALAXY
  GX_DEV_HANDLE device = nullptr;
  bool stream_on = false;
  int64_t color_filter = GX_COLOR_FILTER_NONE;
  std::vector<unsigned char> mono_buffer;
  std::vector<unsigned char> raw8_buffer;
  std::vector<unsigned char> rgb_buffer;
#endif
#ifdef SF2_HAVE_HIKROBOT
  void * hik_device = nullptr;
  bool hik_stream_on = false;
  std::vector<unsigned char> hik_bgr_buffer;
#endif
};

DahengCamera::DahengCamera(const std::string & config_path) : config_path_(config_path)
{
  const auto yaml = YAML::LoadFile(config_path);

  driver_ = yaml["camera"]["driver"] ? yaml["camera"]["driver"].as<std::string>() : "daheng";
  source_path_ =
    yaml["camera"]["source"] ? resolve_path(config_path, yaml["camera"]["source"].as<std::string>()) : "";
  daheng_config_path_ =
    yaml["camera"]["daheng_config_path"]
      ? resolve_path(config_path, yaml["camera"]["daheng_config_path"].as<std::string>())
      : "";
  daheng_sn_ = yaml["camera"]["daheng_sn"] ? yaml["camera"]["daheng_sn"].as<std::string>() : "";
  allow_opencv_fallback_ =
    yaml["camera"]["allow_opencv_fallback"] ? yaml["camera"]["allow_opencv_fallback"].as<bool>() : true;
  opencv_camera_id_ = yaml["camera"]["opencv_id"] ? yaml["camera"]["opencv_id"].as<int>() : 0;
  image_width_ = yaml["camera"]["image_width"] ? yaml["camera"]["image_width"].as<int>() : 640;
  image_height_ = yaml["camera"]["image_height"] ? yaml["camera"]["image_height"].as<int>() : 640;
  frame_rate_ = yaml["camera"]["frame_rate"] ? yaml["camera"]["frame_rate"].as<int>() : 0;
  if (yaml["camera"]["exposure_us"]) {
    exposure_us_ = yaml["camera"]["exposure_us"].as<double>();
  } else if (yaml["camera"]["exposure_ms"]) {
    exposure_us_ = yaml["camera"]["exposure_ms"].as<double>() * 1000.0;
  }
  gain_ = yaml["camera"]["gain"] ? yaml["camera"]["gain"].as<double>() : 10.0;
  offset_x_ = yaml["camera"]["offset_x"] ? yaml["camera"]["offset_x"].as<int>() : -1;
  offset_y_ = yaml["camera"]["offset_y"] ? yaml["camera"]["offset_y"].as<int>() : -1;
  frame_exposure_lag_ms_ = std::clamp(
    yaml["camera"]["frame_exposure_lag_ms"] ? yaml["camera"]["frame_exposure_lag_ms"].as<int>() : 0,
    0, 500);
  file_realtime_pace_ =
    yaml["camera"]["file_realtime_pace"] ? yaml["camera"]["file_realtime_pace"].as<bool>() : true;

  impl_ = std::make_unique<Impl>();

  if (!source_path_.empty() && !daheng_config_path_.empty()) {
    std::cout << "[camera] source file is set; Daheng config will be ignored: "
              << daheng_config_path_ << std::endl;
  }

  const bool prefer_hik = (driver_ == "hik" || driver_ == "hikrobot") && source_path_.empty();
  if (prefer_hik) {
    if (open_hikrobot_capture()) {
      using_fallback_ = false;
      return;
    }
    if (!allow_opencv_fallback_) {
      throw std::runtime_error("failed to open Hikrobot camera and OpenCV fallback is disabled");
    }
  }

  const bool prefer_daheng = driver_ == "daheng" && source_path_.empty();
  if (prefer_daheng) {
    if (open_daheng_capture()) {
      using_fallback_ = false;
      return;
    }
    if (!allow_opencv_fallback_) {
      throw std::runtime_error("failed to open Daheng camera and OpenCV fallback is disabled");
    }
  }

  if (!open_opencv_capture()) {
    throw std::runtime_error("failed to open camera source");
  }
}

DahengCamera::~DahengCamera()
{
#ifdef SF2_HAVE_GALAXY
  if (impl_ && impl_->stream_on && impl_->device != nullptr) {
    GXStreamOff(impl_->device);
    impl_->stream_on = false;
  }
  if (impl_ && impl_->device != nullptr) {
    GXCloseDevice(impl_->device);
    impl_->device = nullptr;
  }
  GXCloseLib();
#endif
#ifdef SF2_HAVE_HIKROBOT
  if (impl_ && impl_->hik_stream_on && impl_->hik_device != nullptr) {
    MV_CC_StopGrabbing(impl_->hik_device);
    impl_->hik_stream_on = false;
  }
  if (impl_ && impl_->hik_device != nullptr) {
    MV_CC_CloseDevice(impl_->hik_device);
    MV_CC_DestroyHandle(impl_->hik_device);
    impl_->hik_device = nullptr;
  }
#endif
  if (capture_.isOpened()) {
    capture_.release();
  }
}

bool DahengCamera::read(cv::Mat & image, std::chrono::steady_clock::time_point & timestamp)
{
#ifdef SF2_HAVE_GALAXY
  if (!using_fallback_ && impl_ && impl_->device != nullptr) {
    PGX_FRAME_BUFFER frame = nullptr;
    auto status = GXDQBuf(impl_->device, &frame, 1000);
    if (status != GX_STATUS_SUCCESS || frame == nullptr) {
      return false;
    }
    PGX_FRAME_BUFFER newer = nullptr;
    while (GXDQBuf(impl_->device, &newer, 0) == GX_STATUS_SUCCESS && newer != nullptr) {
      if (newer->nStatus == GX_FRAME_STATUS_SUCCESS) {
        GXQBuf(impl_->device, frame);
        frame = newer;
      } else {
        GXQBuf(impl_->device, newer);
      }
      newer = nullptr;
    }
    if (frame->nStatus != GX_FRAME_STATUS_SUCCESS) {
      GXQBuf(impl_->device, frame);
      return false;
    }

    const auto width = frame->nWidth;
    const auto height = frame->nHeight;
    const auto pixel_format = frame->nPixelFormat;
    bool converted = true;

    switch (pixel_format) {
      case GX_PIXEL_FORMAT_MONO8: {
        cv::Mat mono(height, width, CV_8UC1, frame->pImgBuf);
        cv::cvtColor(mono, image, cv::COLOR_GRAY2BGR);
        break;
      }
      case GX_PIXEL_FORMAT_BAYER_GR8:
      case GX_PIXEL_FORMAT_BAYER_RG8:
      case GX_PIXEL_FORMAT_BAYER_GB8:
      case GX_PIXEL_FORMAT_BAYER_BG8: {
        impl_->rgb_buffer.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 3);
        auto dx_status = DxRaw8toRGB24(
          static_cast<unsigned char *>(frame->pImgBuf), impl_->rgb_buffer.data(), width, height,
          RAW2RGB_NEIGHBOUR, DX_PIXEL_COLOR_FILTER(impl_->color_filter), false);
        if (dx_status != DX_OK) {
          converted = false;
          break;
        }
        cv::Mat rgb(height, width, CV_8UC3, impl_->rgb_buffer.data());
        cv::cvtColor(rgb, image, cv::COLOR_RGB2BGR);
        break;
      }
      case GX_PIXEL_FORMAT_BGR8: {
        image = cv::Mat(height, width, CV_8UC3, frame->pImgBuf).clone();
        break;
      }
      default:
        converted = false;
        break;
    }

    GXQBuf(impl_->device, frame);
    if (!converted || image.empty()) {
      return false;
    }
    // Host receipt/conversion completion time, NOT the sensor exposure time.
    // Roll back by the calibrated exposure lag so pose matching interpolates
    // the attitude at exposure; without it the used attitude leads the image
    // by ω·lag and world-frame observations drift with gimbal motion
    // (03:48 bench: stationary target bearing tracked pose_yaw 1:1, gimbal
    // pursuit loop 14°→40° until target left the frame).
    timestamp = std::chrono::steady_clock::now() -
                std::chrono::milliseconds(frame_exposure_lag_ms_);
    return true;
  }
#endif

#ifdef SF2_HAVE_HIKROBOT
  if (!using_fallback_ && impl_ && impl_->hik_device != nullptr && impl_->hik_stream_on) {
    MV_FRAME_OUT frame{};
    auto ret = MV_CC_GetImageBuffer(impl_->hik_device, &frame, 1000);
    if (ret != MV_OK || frame.pBufAddr == nullptr) {
      return false;
    }
    MV_FRAME_OUT newer{};
    while (MV_CC_GetImageBuffer(impl_->hik_device, &newer, 0) == MV_OK && newer.pBufAddr != nullptr) {
      MV_CC_FreeImageBuffer(impl_->hik_device, &frame);
      frame = newer;
      std::memset(&newer, 0, sizeof(newer));
    }

    const int width = static_cast<int>(frame.stFrameInfo.nWidth);
    const int height = static_cast<int>(frame.stFrameInfo.nHeight);
    bool converted = false;
    if (width > 0 && height > 0) {
      if (frame.stFrameInfo.enPixelType == PixelType_Gvsp_BGR8_Packed) {
        image = cv::Mat(height, width, CV_8UC3, frame.pBufAddr).clone();
        converted = !image.empty();
      } else {
        const size_t dst_size = static_cast<size_t>(width) * static_cast<size_t>(height) * 3u;
        impl_->hik_bgr_buffer.resize(dst_size);
        MV_CC_PIXEL_CONVERT_PARAM cvt_param{};
        cvt_param.nWidth = frame.stFrameInfo.nWidth;
        cvt_param.nHeight = frame.stFrameInfo.nHeight;
        cvt_param.pSrcData = frame.pBufAddr;
        cvt_param.nSrcDataLen = frame.stFrameInfo.nFrameLen;
        cvt_param.enSrcPixelType = frame.stFrameInfo.enPixelType;
        cvt_param.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
        cvt_param.pDstBuffer = impl_->hik_bgr_buffer.data();
        cvt_param.nDstBufferSize = static_cast<unsigned int>(dst_size);
        if (MV_CC_ConvertPixelType(impl_->hik_device, &cvt_param) == MV_OK) {
          image = cv::Mat(height, width, CV_8UC3, impl_->hik_bgr_buffer.data()).clone();
          converted = !image.empty();
        }
      }
    }

    MV_CC_FreeImageBuffer(impl_->hik_device, &frame);
    if (!converted || image.empty()) {
      return false;
    }
    timestamp = std::chrono::steady_clock::now() -
                std::chrono::milliseconds(frame_exposure_lag_ms_);
    return true;
  }
#endif

  if (!capture_.isOpened()) {
    return false;
  }
  if (capture_.read(image) && !image.empty()) {
    if (opened_from_file_) {
      reset_file_time_origin_if_needed();
      timestamp = compute_file_timestamp();
      pace_file_replay(timestamp);
    } else {
      timestamp = std::chrono::steady_clock::now() -
                  std::chrono::milliseconds(frame_exposure_lag_ms_);
    }
    return true;
  }
  if (opened_from_file_ && !source_path_.empty()) {
    file_time_offset_s_ += std::max(last_file_media_time_s_ + file_frame_interval_s_, file_frame_interval_s_);
    last_file_media_time_s_ = 0.0;
    capture_.release();
    if (open_opencv_capture() && capture_.read(image) && !image.empty()) {
      reset_file_time_origin_if_needed();
      timestamp = compute_file_timestamp();
      pace_file_replay(timestamp);
      return true;
    }
  }
  return false;
}

bool DahengCamera::using_galaxy() const { return !using_fallback_; }
bool DahengCamera::using_fallback() const { return using_fallback_; }
bool DahengCamera::opened_from_file() const { return opened_from_file_; }

bool DahengCamera::open_opencv_capture()
{
  capture_.release();
  if (!source_path_.empty()) {
    opened_from_file_ = true;
    capture_.open(source_path_);
  } else {
    opened_from_file_ = false;
    capture_.open(opencv_camera_id_);
  }

  if (!capture_.isOpened()) {
    return false;
  }
  if (!opened_from_file_) {
    if (image_width_ > 0) {
      capture_.set(cv::CAP_PROP_FRAME_WIDTH, image_width_);
    }
    if (image_height_ > 0) {
      capture_.set(cv::CAP_PROP_FRAME_HEIGHT, image_height_);
    }
    if (frame_rate_ > 0) {
      capture_.set(cv::CAP_PROP_FPS, frame_rate_);
    }
  } else {
    // 时间原点推迟到首帧读取(reset_file_time_origin_if_needed):capture
    // 打开与首帧之间隔着引擎加载等一次性开销(实测 ~0.9s),若以打开时刻
    // 为原点,离线帧一出生就超出 v3 流水线 200ms 新鲜度门槛而全部丢弃
    const auto capture_fps = capture_.get(cv::CAP_PROP_FPS);
    const auto effective_fps = capture_fps > 1.0 ? capture_fps : static_cast<double>(frame_rate_);
    if (effective_fps > 1.0) {
      file_frame_interval_s_ = 1.0 / effective_fps;
    } else {
      file_frame_interval_s_ = 1.0 / 30.0;
    }
  }
  std::cout << "[camera] opened " << (opened_from_file_ ? source_path_ : "opencv camera") << std::endl;
  return true;
}

std::chrono::steady_clock::time_point DahengCamera::compute_file_timestamp()
{
  double media_time_s = capture_.get(cv::CAP_PROP_POS_MSEC) / 1000.0;
  if (!std::isfinite(media_time_s) || media_time_s <= 0.0) {
    const auto frame_index = capture_.get(cv::CAP_PROP_POS_FRAMES);
    if (std::isfinite(frame_index) && frame_index > 0.0) {
      media_time_s = std::max(0.0, (frame_index - 1.0) * file_frame_interval_s_);
    } else {
      media_time_s = last_file_media_time_s_ + file_frame_interval_s_;
    }
  }

  if (media_time_s + 1e-6 < last_file_media_time_s_) {
    media_time_s = last_file_media_time_s_ + file_frame_interval_s_;
  }
  last_file_media_time_s_ = media_time_s;

  const auto offset = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(file_time_offset_s_ + media_time_s));
  return file_time_origin_ + offset;
}

void DahengCamera::reset_file_time_origin_if_needed()
{
  if (file_time_origin_ == std::chrono::steady_clock::time_point::min()) {
    file_time_origin_ = std::chrono::steady_clock::now();
    file_time_offset_s_ = 0.0;
    last_file_media_time_s_ = 0.0;
  }
}

void DahengCamera::pace_file_replay(
  const std::chrono::steady_clock::time_point & media_timestamp)
{
  if (!file_realtime_pace_) return;
  const auto now = std::chrono::steady_clock::now();
  if (media_timestamp > now) {
    std::this_thread::sleep_until(media_timestamp);
    return;
  }
  // 处理跟不上媒体节奏(如推理慢于视频帧率)时,帧龄会单调累积并超出
  // v3 流水线的新鲜度门槛;重锚时间线把欠账压回阈值内,回放节奏不破坏
  const auto behind = now - media_timestamp;
  if (behind > std::chrono::milliseconds(20)) {
    file_time_origin_ += behind;
  }
}

bool DahengCamera::open_daheng_capture()
{
#ifndef SF2_HAVE_GALAXY
  std::cerr << "[camera] Galaxy SDK not available, using OpenCV fallback" << std::endl;
  return false;
#else
  warn_if_galaxy_log_path_unwritable();
  auto status = GXInitLib();
  if (status != GX_STATUS_SUCCESS) {
    std::cerr << "[camera] GXInitLib failed: " << gx_error_string(status)
              << ". Check /etc/Galaxy/cfg/log4cplus.properties and write access to /var/log/Galaxy/SDK.log."
              << std::endl;
    return false;
  }

  uint32_t device_count = 0;
  status = GXUpdateAllDeviceList(&device_count, 1000);
  if (status != GX_STATUS_SUCCESS || device_count == 0) {
    std::cerr << "[camera] no Daheng device found" << std::endl;
    return false;
  }

  uint32_t device_index = 1;
  if (!daheng_sn_.empty()) {
    const auto matched_index = find_daheng_device_index(daheng_sn_, device_count);
    if (!matched_index.has_value()) {
      std::cerr << "[camera] requested Daheng device not found in SDK list: " << daheng_sn_ << std::endl;
      return false;
    }
    device_index = *matched_index;
  }
  status = GXOpenDeviceByIndex(device_index, &impl_->device);
  if (status != GX_STATUS_SUCCESS || impl_->device == nullptr) {
    std::cerr << "[camera] GXOpenDeviceByIndex(" << device_index << ") failed: "
              << gx_error_string(status) << std::endl;
    return false;
  }

  if (!daheng_config_path_.empty()) {
    std::cout << "[camera] importing Daheng config: " << daheng_config_path_ << std::endl;
    status = GXImportConfigFile(impl_->device, daheng_config_path_.c_str(), true);
    if (status != GX_STATUS_SUCCESS) {
      std::cerr << "[camera] failed to import config: " << gx_error_string(status) << std::endl;
    }
  } else {
    std::cout << "[camera] Daheng config not set; using device-side defaults" << std::endl;
  }

  bool is_implemented = false;
  status = GXIsImplemented(impl_->device, GX_ENUM_PIXEL_COLOR_FILTER, &is_implemented);
  if (status == GX_STATUS_SUCCESS && is_implemented) {
    GXGetEnum(impl_->device, GX_ENUM_PIXEL_COLOR_FILTER, &impl_->color_filter);
  }

  status = GXStreamOn(impl_->device);
  if (status != GX_STATUS_SUCCESS) {
    std::cerr << "[camera] GXStreamOn failed: " << gx_error_string(status) << std::endl;
    return false;
  }
  impl_->stream_on = true;
  std::cout << "[camera] Daheng camera opened" << std::endl;
  return true;
#endif
}

bool DahengCamera::open_hikrobot_capture()
{
#ifndef SF2_HAVE_HIKROBOT
  std::cerr << "[camera] Hikrobot MVS SDK not available, using OpenCV fallback" << std::endl;
  return false;
#else
  MV_CC_DEVICE_INFO_LIST device_list{};
  auto ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK || device_list.nDeviceNum == 0) {
    std::cerr << "[camera] no Hikrobot USB device found (ret=" << std::hex << ret << std::dec << ")" << std::endl;
    return false;
  }

  unsigned int selected_idx = 0;
  for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
    const auto * info = device_list.pDeviceInfo[i];
    if (info != nullptr && info->nTLayerType == MV_USB_DEVICE) {
      const char * model = reinterpret_cast<const char *>(info->SpecialInfo.stUsb3VInfo.chModelName);
      const char * sn = reinterpret_cast<const char *>(info->SpecialInfo.stUsb3VInfo.chSerialNumber);
      std::cout << "[camera] enumerated Hikrobot[" << i << "] model=" << model << " sn=" << sn << std::endl;
      if (!daheng_sn_.empty() && std::string(sn).find(daheng_sn_) != std::string::npos) {
        selected_idx = i;
      }
    }
  }

  ret = MV_CC_CreateHandle(&impl_->hik_device, device_list.pDeviceInfo[selected_idx]);
  if (ret != MV_OK || impl_->hik_device == nullptr) {
    std::cerr << "[camera] MV_CC_CreateHandle failed: 0x" << std::hex << ret << std::dec << std::endl;
    return false;
  }

  ret = MV_CC_OpenDevice(impl_->hik_device);
  if (ret != MV_OK) {
    std::cerr << "[camera] MV_CC_OpenDevice failed: 0x" << std::hex << ret << std::dec << std::endl;
    MV_CC_DestroyHandle(impl_->hik_device);
    impl_->hik_device = nullptr;
    return false;
  }

  // Reset offsets before setting ROI dimensions
  MV_CC_SetIntValue(impl_->hik_device, "OffsetX", 0);
  MV_CC_SetIntValue(impl_->hik_device, "OffsetY", 0);
  if (image_width_ > 0 && image_height_ > 0) {
    MVCC_INTVALUE w_info{}, h_info{};
    if (MV_CC_GetIntValue(impl_->hik_device, "Width", &w_info) == MV_OK &&
        MV_CC_GetIntValue(impl_->hik_device, "Height", &h_info) == MV_OK) {
      const unsigned int target_w = std::min<unsigned int>(static_cast<unsigned int>(image_width_), w_info.nMax);
      const unsigned int target_h = std::min<unsigned int>(static_cast<unsigned int>(image_height_), h_info.nMax);
      MV_CC_SetIntValue(impl_->hik_device, "Width", target_w);
      MV_CC_SetIntValue(impl_->hik_device, "Height", target_h);
      const unsigned int ox = offset_x_ >= 0
        ? static_cast<unsigned int>(offset_x_)
        : ((w_info.nMax - target_w) / 2u) & ~3u;
      const unsigned int oy = offset_y_ >= 0
        ? static_cast<unsigned int>(offset_y_)
        : ((h_info.nMax - target_h) / 2u) & ~3u;
      MV_CC_SetIntValue(impl_->hik_device, "OffsetX", ox);
      MV_CC_SetIntValue(impl_->hik_device, "OffsetY", oy);
      std::cout << "[camera] Hikrobot ROI: " << target_w << "x" << target_h
                << " offset=(" << ox << "," << oy << ")" << std::endl;
    }
  }

  MV_CC_SetEnumValue(impl_->hik_device, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_ONCE);
  MV_CC_SetEnumValue(impl_->hik_device, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  MV_CC_SetEnumValue(impl_->hik_device, "GainAuto", MV_GAIN_MODE_OFF);
  MV_CC_SetFloatValue(impl_->hik_device, "ExposureTime", static_cast<float>(exposure_us_));
  MV_CC_SetFloatValue(impl_->hik_device, "Gain", static_cast<float>(gain_));
  if (frame_rate_ > 0) {
    MV_CC_SetBoolValue(impl_->hik_device, "AcquisitionFrameRateEnable", true);
    MV_CC_SetFloatValue(impl_->hik_device, "AcquisitionFrameRate", static_cast<float>(frame_rate_));
  }

  ret = MV_CC_StartGrabbing(impl_->hik_device);
  if (ret != MV_OK) {
    std::cerr << "[camera] MV_CC_StartGrabbing failed: 0x" << std::hex << ret << std::dec << std::endl;
    MV_CC_CloseDevice(impl_->hik_device);
    MV_CC_DestroyHandle(impl_->hik_device);
    impl_->hik_device = nullptr;
    return false;
  }
  impl_->hik_stream_on = true;
  std::cout << "[camera] Hikrobot camera opened (exposure_us=" << exposure_us_
            << ", gain=" << gain_ << ")" << std::endl;
  return true;
#endif
}

}  // namespace io
}  // namespace sf2
