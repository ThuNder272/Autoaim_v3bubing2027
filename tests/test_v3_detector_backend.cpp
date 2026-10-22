#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include "vision/yolo_detector.hpp"

TEST(V3DetectorBackend, MissingEngineDoesNotFallBackToCpu)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_v3_missing_engine_" + std::to_string(
                      std::chrono::steady_clock::now().time_since_epoch().count()) + ".yaml");
  {
    std::ofstream yaml(path);
    yaml << "serial:\n"
            "  protocol: absolute_inertial_v3_lite_v1\n"
            "detector:\n"
            "  backend: tensorrt\n"
            "  model_path: /definitely/missing/model.onnx\n"
            "  engine_path: /definitely/missing/model.engine\n";
  }

  try {
    sf2::vision::YoloDetector detector(path.string());
    FAIL() << "V3 accepted a missing TensorRT engine";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("TensorRT engine"), std::string::npos);
  } catch (const std::exception & error) {
    FAIL() << "V3 fell back to a different backend: " << error.what();
  }
  std::error_code ignored;
  std::filesystem::remove(path, ignored);
}
