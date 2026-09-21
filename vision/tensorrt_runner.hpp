#ifndef SF2_CPP__VISION__TENSORRT_RUNNER_HPP
#define SF2_CPP__VISION__TENSORRT_RUNNER_HPP

#include <opencv2/core.hpp>

#include <string>

namespace sf2
{
namespace vision
{

class TensorRtRunner
{
public:
  explicit TensorRtRunner(const std::string & engine_path);
  ~TensorRtRunner();

  TensorRtRunner(const TensorRtRunner &) = delete;
  TensorRtRunner & operator=(const TensorRtRunner &) = delete;

  int input_width() const;
  int input_height() const;
  cv::Mat infer(const cv::Mat & blob);

private:
  struct Impl;
  Impl * impl_ = nullptr;
};

}  // namespace vision
}  // namespace sf2

#endif
