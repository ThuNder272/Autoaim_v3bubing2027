#include "vision/tensorrt_runner.hpp"

#include <cstddef>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef SF2_HAVE_TENSORRT
#include <cuda_runtime_api.h>
#include <NvInfer.h>
#endif

namespace sf2
{
namespace vision
{

#ifdef SF2_HAVE_TENSORRT
namespace
{
class Logger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity > Severity::kWARNING) {
      return;
    }
    (void)msg;
  }
};

template <typename T>
struct DestroyDeleter
{
  void operator()(T * ptr) const
  {
    if (ptr == nullptr) {
      return;
    }
#if NV_TENSORRT_MAJOR >= 10
    delete ptr;
#else
    ptr->destroy();
#endif
  }
};

std::size_t volume_from_dims(const nvinfer1::Dims & dims)
{
  if (dims.nbDims <= 0) {
    return 0;
  }
  std::size_t volume = 1;
  for (int i = 0; i < dims.nbDims; ++i) {
    if (dims.d[i] <= 0) {
      return 0;
    }
    volume *= static_cast<std::size_t>(dims.d[i]);
  }
  return volume;
}

void check_cuda(cudaError_t status, const std::string & context)
{
  if (status != cudaSuccess) {
    throw std::runtime_error(context + ": " + cudaGetErrorString(status));
  }
}

struct BindingInfo
{
  std::string name;
  nvinfer1::Dims dims{};
  std::size_t bytes = 0;
  void * device_ptr = nullptr;
  bool is_input = false;
};
}  // namespace
#endif

struct TensorRtRunner::Impl
{
#ifdef SF2_HAVE_TENSORRT
  Logger logger;
  std::unique_ptr<nvinfer1::IRuntime, DestroyDeleter<nvinfer1::IRuntime>> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine, DestroyDeleter<nvinfer1::ICudaEngine>> engine;
  std::unique_ptr<nvinfer1::IExecutionContext, DestroyDeleter<nvinfer1::IExecutionContext>> context;
  std::vector<BindingInfo> bindings;
  int input_binding = -1;
  int output_binding = -1;
  int input_width = 0;
  int input_height = 0;
  cudaStream_t stream = nullptr;
#endif
};

TensorRtRunner::TensorRtRunner(const std::string & engine_path)
{
  impl_ = new Impl();
#ifdef SF2_HAVE_TENSORRT
  std::ifstream stream(engine_path, std::ios::binary);
  if (!stream.is_open()) {
    throw std::runtime_error("failed to open TensorRT engine: " + engine_path);
  }
  stream.seekg(0, std::ios::end);
  const auto size = static_cast<std::size_t>(stream.tellg());
  stream.seekg(0, std::ios::beg);
  std::vector<char> data(size);
  stream.read(data.data(), static_cast<std::streamsize>(data.size()));
  if (!stream) {
    throw std::runtime_error("failed to read TensorRT engine: " + engine_path);
  }

  impl_->runtime.reset(nvinfer1::createInferRuntime(impl_->logger));
  if (!impl_->runtime) {
    throw std::runtime_error("failed to create TensorRT runtime");
  }
  impl_->engine.reset(impl_->runtime->deserializeCudaEngine(data.data(), data.size()));
  if (!impl_->engine) {
    throw std::runtime_error("failed to deserialize TensorRT engine");
  }
  impl_->context.reset(impl_->engine->createExecutionContext());
  if (!impl_->context) {
    throw std::runtime_error("failed to create TensorRT execution context");
  }

#if NV_TENSORRT_MAJOR >= 10
  const int binding_count = impl_->engine->getNbIOTensors();
#else
  const int binding_count = impl_->engine->getNbBindings();
#endif
  impl_->bindings.resize(static_cast<std::size_t>(binding_count));

  for (int index = 0; index < binding_count; ++index) {
    BindingInfo info;
#if NV_TENSORRT_MAJOR >= 10
    info.name = impl_->engine->getIOTensorName(index);
    info.dims = impl_->engine->getTensorShape(info.name.c_str());
    info.is_input = impl_->engine->getTensorIOMode(info.name.c_str()) == nvinfer1::TensorIOMode::kINPUT;
#else
    info.name = impl_->engine->getBindingName(index);
    info.dims = impl_->engine->getBindingDimensions(index);
    info.is_input = impl_->engine->bindingIsInput(index);
#endif
    info.bytes = volume_from_dims(info.dims) * sizeof(float);
    if (info.bytes == 0) {
      throw std::runtime_error("TensorRT engine has dynamic or invalid tensor shape for: " + info.name);
    }
    check_cuda(cudaMalloc(&info.device_ptr, info.bytes), "cudaMalloc");
    impl_->bindings[static_cast<std::size_t>(index)] = info;
    if (info.is_input) {
      impl_->input_binding = index;
      impl_->input_height = info.dims.d[info.dims.nbDims - 2];
      impl_->input_width = info.dims.d[info.dims.nbDims - 1];
    } else {
      impl_->output_binding = index;
    }
  }

  if (impl_->input_binding < 0 || impl_->output_binding < 0) {
    throw std::runtime_error("TensorRT engine must expose exactly one input and one output");
  }
  check_cuda(cudaStreamCreate(&impl_->stream), "cudaStreamCreate");

#if NV_TENSORRT_MAJOR >= 10
  for (const auto & binding : impl_->bindings) {
    if (!impl_->context->setTensorAddress(binding.name.c_str(), binding.device_ptr)) {
      throw std::runtime_error("failed to set TensorRT tensor address for: " + binding.name);
    }
  }
#endif
#else
  (void)engine_path;
  throw std::runtime_error("TensorRT support was not compiled in");
#endif
}

TensorRtRunner::~TensorRtRunner()
{
  if (impl_ == nullptr) {
    return;
  }
#ifdef SF2_HAVE_TENSORRT
  for (auto & binding : impl_->bindings) {
    if (binding.device_ptr != nullptr) {
      cudaFree(binding.device_ptr);
      binding.device_ptr = nullptr;
    }
  }
  if (impl_->stream != nullptr) {
    cudaStreamDestroy(impl_->stream);
  }
#endif
  delete impl_;
}

int TensorRtRunner::input_width() const
{
#ifdef SF2_HAVE_TENSORRT
  return impl_->input_width;
#else
  return 0;
#endif
}

int TensorRtRunner::input_height() const
{
#ifdef SF2_HAVE_TENSORRT
  return impl_->input_height;
#else
  return 0;
#endif
}

cv::Mat TensorRtRunner::infer(const cv::Mat & blob)
{
#ifdef SF2_HAVE_TENSORRT
  const auto & input = impl_->bindings[static_cast<std::size_t>(impl_->input_binding)];
  const auto & output = impl_->bindings[static_cast<std::size_t>(impl_->output_binding)];
  const auto input_bytes = static_cast<std::size_t>(blob.total()) * blob.elemSize();
  if (input_bytes != input.bytes) {
    throw std::runtime_error("TensorRT input blob size mismatch");
  }

  check_cuda(
    cudaMemcpyAsync(input.device_ptr, blob.ptr<void>(), input_bytes, cudaMemcpyHostToDevice, impl_->stream),
    "cudaMemcpyAsync H2D");

#if NV_TENSORRT_MAJOR >= 10
  if (!impl_->context->enqueueV3(impl_->stream)) {
    throw std::runtime_error("TensorRT enqueueV3 failed");
  }
  const auto dims = impl_->context->getTensorShape(output.name.c_str());
#else
  std::vector<void *> raw_bindings;
  raw_bindings.reserve(impl_->bindings.size());
  for (const auto & binding : impl_->bindings) {
    raw_bindings.push_back(binding.device_ptr);
  }
  if (!impl_->context->enqueueV2(raw_bindings.data(), impl_->stream, nullptr)) {
    throw std::runtime_error("TensorRT enqueueV2 failed");
  }
  const auto dims = impl_->engine->getBindingDimensions(impl_->output_binding);
#endif

  std::vector<int> shape;
  shape.reserve(static_cast<std::size_t>(dims.nbDims));
  for (int i = 0; i < dims.nbDims; ++i) {
    shape.push_back(dims.d[i]);
  }
  cv::Mat result(static_cast<int>(shape.size()), shape.data(), CV_32F);
  check_cuda(
    cudaMemcpyAsync(result.ptr<void>(), output.device_ptr, output.bytes, cudaMemcpyDeviceToHost, impl_->stream),
    "cudaMemcpyAsync D2H");
  check_cuda(cudaStreamSynchronize(impl_->stream), "cudaStreamSynchronize");
  return result;
#else
  (void)blob;
  throw std::runtime_error("TensorRT support was not compiled in");
#endif
}

}  // namespace vision
}  // namespace sf2
