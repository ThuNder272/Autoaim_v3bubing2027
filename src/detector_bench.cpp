#include <opencv2/core.hpp>

#include <chrono>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "io/daheng_camera.hpp"
#include "vision/yolo_detector.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2 || argc > 4) {
    std::cerr << "usage: sf2_detector_bench <config.yaml> [iterations] [--camera]\n";
    return 2;
  }
  const int iterations = argc >= 3 ? std::atoi(argv[2]) : 50;
  const bool use_camera = argc == 4 && std::string(argv[3]) == "--camera";
  if (iterations <= 0 || (argc == 4 && !use_camera)) {
    std::cerr << "iterations must be positive\n";
    return 2;
  }

  try {
    sf2::vision::YoloDetector detector(argv[1]);
    std::unique_ptr<sf2::io::DahengCamera> camera;
    if (use_camera) {
      camera = std::make_unique<sf2::io::DahengCamera>(argv[1]);
    }
    cv::Mat frame(640, 640, CV_8UC3);
    if (!use_camera) {
      cv::randu(frame, 0, 256);
    }
    const auto read_frame = [&] {
      if (!camera) {
        return;
      }
      std::chrono::steady_clock::time_point timestamp;
      if (!camera->read(frame, timestamp)) {
        throw std::runtime_error("camera read failed");
      }
    };
    for (int i = 0; i < 5; ++i) {
      read_frame();
      detector.detect(frame);
    }

    double camera_ms = 0.0;
    double preprocess_ms = 0.0;
    double forward_ms = 0.0;
    double postprocess_ms = 0.0;
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < iterations; ++i) {
      const auto capture_begin = std::chrono::steady_clock::now();
      read_frame();
      camera_ms += std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - capture_begin).count();
      detector.detect(frame);
      preprocess_ms += detector.last_preprocess_ms();
      forward_ms += detector.last_forward_ms();
      postprocess_ms += detector.last_postprocess_ms();
    }
    const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    std::cout << "iterations=" << iterations
              << " pipeline_fps=" << iterations / seconds
              << " camera_ms=" << camera_ms / iterations
              << " preprocess_ms=" << preprocess_ms / iterations
              << " forward_ms=" << forward_ms / iterations
              << " postprocess_ms=" << postprocess_ms / iterations << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "[sf2_detector_bench] " << error.what() << '\n';
    return 1;
  }
}
