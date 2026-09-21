#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef SF2_HAVE_TENSORRT
#include <cuda_runtime_api.h>
#include <NvInfer.h>
#endif

namespace
{
#ifdef SF2_HAVE_TENSORRT
class Logger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity > Severity::kWARNING) {
      return;
    }
    std::cerr << "[trt_probe] " << msg << std::endl;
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

std::string dims_to_string(const nvinfer1::Dims & dims)
{
  std::string out = "[";
  for (int i = 0; i < dims.nbDims; ++i) {
    if (i > 0) {
      out += ", ";
    }
    out += std::to_string(dims.d[i]);
  }
  out += "]";
  return out;
}
#endif
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: sf2_trt_probe <engine_path>" << std::endl;
    return 2;
  }

#ifndef SF2_HAVE_TENSORRT
  (void)argv;
  std::cerr << "[trt_probe] TensorRT support was not compiled in" << std::endl;
  return 1;
#else
  const std::string engine_path = argv[1];
  std::cerr << "[trt_probe] engine=" << engine_path << std::endl;

  int device_count = 0;
  const auto cuda_status = cudaGetDeviceCount(&device_count);
  if (cuda_status != cudaSuccess) {
    std::cerr << "[trt_probe] cudaGetDeviceCount failed: " << cudaGetErrorString(cuda_status)
              << std::endl;
    return 1;
  }
  if (device_count <= 0) {
    std::cerr << "[trt_probe] no CUDA device available" << std::endl;
    return 1;
  }
  std::cerr << "[trt_probe] cuda_devices=" << device_count << std::endl;

  std::ifstream stream(engine_path, std::ios::binary);
  if (!stream.is_open()) {
    std::cerr << "[trt_probe] failed to open engine" << std::endl;
    return 1;
  }
  stream.seekg(0, std::ios::end);
  const auto size = static_cast<std::size_t>(stream.tellg());
  stream.seekg(0, std::ios::beg);
  std::vector<char> data(size);
  stream.read(data.data(), static_cast<std::streamsize>(data.size()));
  if (!stream) {
    std::cerr << "[trt_probe] failed to read engine" << std::endl;
    return 1;
  }
  std::cerr << "[trt_probe] bytes=" << data.size() << std::endl;

  Logger logger;
  std::cerr << "[trt_probe] create runtime" << std::endl;
  std::unique_ptr<nvinfer1::IRuntime, DestroyDeleter<nvinfer1::IRuntime>> runtime(
    nvinfer1::createInferRuntime(logger));
  if (!runtime) {
    std::cerr << "[trt_probe] failed to create runtime" << std::endl;
    return 1;
  }

  std::cerr << "[trt_probe] deserialize engine" << std::endl;
  std::unique_ptr<nvinfer1::ICudaEngine, DestroyDeleter<nvinfer1::ICudaEngine>> engine(
    runtime->deserializeCudaEngine(data.data(), data.size()));
  if (!engine) {
    std::cerr << "[trt_probe] failed to deserialize engine" << std::endl;
    return 1;
  }

  std::cerr << "[trt_probe] create execution context" << std::endl;
  std::unique_ptr<nvinfer1::IExecutionContext, DestroyDeleter<nvinfer1::IExecutionContext>> context(
    engine->createExecutionContext());
  if (!context) {
    std::cerr << "[trt_probe] failed to create execution context" << std::endl;
    return 1;
  }

#if NV_TENSORRT_MAJOR >= 10
  const int tensor_count = engine->getNbIOTensors();
  std::cerr << "[trt_probe] io_tensors=" << tensor_count << std::endl;
  for (int index = 0; index < tensor_count; ++index) {
    const char * name = engine->getIOTensorName(index);
    const auto dims = engine->getTensorShape(name);
    const auto mode = engine->getTensorIOMode(name);
    std::cerr << "[trt_probe] tensor[" << index << "] name=" << name
              << " mode=" << (mode == nvinfer1::TensorIOMode::kINPUT ? "input" : "output")
              << " dims=" << dims_to_string(dims) << std::endl;
  }
#else
  const int tensor_count = engine->getNbBindings();
  std::cerr << "[trt_probe] bindings=" << tensor_count << std::endl;
  for (int index = 0; index < tensor_count; ++index) {
    const auto dims = engine->getBindingDimensions(index);
    std::cerr << "[trt_probe] binding[" << index << "] name=" << engine->getBindingName(index)
              << " mode=" << (engine->bindingIsInput(index) ? "input" : "output")
              << " dims=" << dims_to_string(dims) << std::endl;
  }
#endif

  std::cerr << "[trt_probe] ok" << std::endl;
  return 0;
#endif
}
