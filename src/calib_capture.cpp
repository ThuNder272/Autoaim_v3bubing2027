// sf2_calib_capture: 相机标定采图工具(带实时预览+倒计时)。
// 用与实跑完全相同的配置/ROI 采集棋盘格图像,保存 PNG 到 ./calib_images/。
// 用法: ./build/sf2_calib_capture <config> [张数=30] [间隔s=2] [启动延时s=5]
// 需在 NX 桌面环境运行(DISPLAY=:0),窗口显示实时画面:
//   启动延时内大字倒计时 → 每[间隔]s 存一张(画面闪 SAVED)→ 中途显示下一张倒计时。
// 拍摄要领: 棋盘贴平;距离 0.3~1.5m;占画面 1/3~2/3;四角+中央都要覆盖;
// 每张换姿势(正对/倾斜 20~30°);拍时端稳。

#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "io/daheng_camera.hpp"

namespace
{
double now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
    .count();
}
}  // namespace

int main(int argc, char * argv[])
{
  const std::string config_path = argc > 1 ? argv[1] : "configs/sentry_mer139.yaml";
  const int target_count = argc > 2 ? std::stoi(argv[2]) : 30;
  const double interval_s = argc > 3 ? std::stod(argv[3]) : 2.0;
  const double start_delay_s = argc > 4 ? std::stod(argv[4]) : 5.0;

  sf2::io::DahengCamera camera(config_path);
  cv::Mat frame;
  std::chrono::steady_clock::time_point timestamp;
  if (!camera.read(frame, timestamp) || frame.empty()) {
    std::cerr << "camera open/read failed (config: " << config_path << ")\n";
    return 1;
  }
  std::cout << "camera OK " << frame.cols << "x" << frame.rows << ", preview starting\n";
  std::filesystem::create_directories("calib_images");

  const std::string window = "calib_capture";
  cv::namedWindow(window, cv::WINDOW_AUTOSIZE);

  const double t_start = now_s();
  const double t_first_shot = t_start + start_delay_s;
  double t_next_shot = t_first_shot;
  int saved = 0;
  std::string flash_text;
  double flash_until = 0.0;

  while (saved < target_count) {
    if (!camera.read(frame, timestamp) || frame.empty()) {
      std::cerr << "read failed\n";
      return 1;
    }
    cv::Mat view = frame.clone();
    const double t = now_s();
    const int next_shot_countdown = static_cast<int>(t_next_shot - t) + 1;

    if (t < t_first_shot) {
      // 启动倒计时
      const int remain = static_cast<int>(t_first_shot - t) + 1;
      cv::putText(
        view, std::to_string(remain), {view.cols / 2 - 60, view.rows / 2 + 60},
        cv::FONT_HERSHEY_SIMPLEX, 4.0, {0, 255, 255}, 8);
      cv::putText(
        view, "get ready / hold the board", {30, 60}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
        {0, 255, 255}, 2);
    } else {
      if (t >= t_next_shot) {
        const std::string name =
          "calib_images/board_" + std::to_string(saved + 1) + ".png";
        cv::imwrite(name, frame);  // 保存干净帧(无叠加)
        ++saved;
        flash_text = "SAVED #" + std::to_string(saved);
        flash_until = t + 0.8;
        t_next_shot = t + interval_s;
        std::cout << "[" << saved << "/" << target_count << "] saved " << name
                  << " - move the board\n";
      }
      if (t < flash_until) {
        cv::putText(
          view, flash_text, {30, 110}, cv::FONT_HERSHEY_SIMPLEX, 1.2, {0, 255, 0}, 3);
      }
      cv::putText(
        view, "next shot in " + std::to_string(std::max(0, next_shot_countdown)) + "s",
        {30, 60}, cv::FONT_HERSHEY_SIMPLEX, 0.8, {0, 255, 255}, 2);
      cv::putText(
        view, std::to_string(saved) + "/" + std::to_string(target_count), {30, 150},
        cv::FONT_HERSHEY_SIMPLEX, 0.8, {255, 255, 0}, 2);
    }

    cv::imshow(window, view);
    if (cv::waitKey(1) == 27) {  // ESC 中止
      std::cout << "ESC, stop at " << saved << " images\n";
      break;
    }
  }
  cv::destroyWindow(window);
  std::cout << "done. images in calib_images/ (run tools/calibrate_camera.py)\n";
  return 0;
}
