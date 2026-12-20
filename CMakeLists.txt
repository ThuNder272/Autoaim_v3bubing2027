cmake_minimum_required(VERSION 3.16)
project(autoaim_workv3 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

option(SF2_BUILD_TESTS "Build unit tests" OFF)
option(SF2_USE_OV_RUNTIME "Use OpenVINO C++ runtime for detector inference" OFF)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio calib3d dnn)
if(SF2_USE_OV_RUNTIME)
  find_package(OpenVINO REQUIRED)
endif()
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 QUIET NO_MODULE)
find_package(GalaxySDK QUIET)

find_path(
  YAML_CPP_INCLUDE_DIR
  NAMES yaml-cpp/yaml.h
  HINTS
    "${yaml-cpp_DIR}/../../../include"
    "$ENV{CONDA_PREFIX}/include"
    /usr/include
    /usr/local/include
)

find_library(
  YAML_CPP_LIBRARY
  NAMES yaml-cpp
  HINTS
    "${yaml-cpp_DIR}/../../../lib"
    "$ENV{CONDA_PREFIX}/lib"
    /usr/lib
    /usr/local/lib
)

find_path(
  TENSORRT_INCLUDE_DIR
  NAMES NvInfer.h
  HINTS
    "${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/include/x86_64-linux-gnu"
    "$ENV{TENSORRT_ROOT}/include"
    "$ENV{TENSORRT_ROOT}/include/x86_64-linux-gnu"
    "$ENV{CONDA_PREFIX}/include"
    /usr/include
    /usr/include/x86_64-linux-gnu
    /usr/local/TensorRT/include
)
find_library(
  TENSORRT_LIBRARY
  NAMES nvinfer
  HINTS
    "${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/lib"
    "$ENV{TENSORRT_ROOT}/lib"
    "$ENV{TENSORRT_ROOT}/lib64"
    "$ENV{CONDA_PREFIX}/lib"
    /usr/lib
    /usr/lib/x86_64-linux-gnu
    /usr/local/TensorRT/lib
    /usr/local/TensorRT/lib64
)
find_library(
  TENSORRT_PLUGIN_LIBRARY
  NAMES nvinfer_plugin
  HINTS
    "${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/lib"
    "$ENV{TENSORRT_ROOT}/lib"
    "$ENV{TENSORRT_ROOT}/lib64"
    "$ENV{CONDA_PREFIX}/lib"
    /usr/lib
    /usr/lib/x86_64-linux-gnu
    /usr/local/TensorRT/lib
    /usr/local/TensorRT/lib64
)
find_library(
  CUDA_RUNTIME_LIBRARY
  NAMES cudart
  HINTS
    "${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/lib"
    "$ENV{CONDA_PREFIX}/lib"
    /usr/local/cuda/lib64
    /usr/lib/x86_64-linux-gnu
)

set(SF2_HAVE_TENSORRT OFF)
if(TENSORRT_INCLUDE_DIR AND TENSORRT_LIBRARY AND TENSORRT_PLUGIN_LIBRARY AND CUDA_RUNTIME_LIBRARY)
  set(SF2_HAVE_TENSORRT ON)
endif()

# Shared include directories for TensorRT/CUDA consumers (sf2_vision, sf2_trt_probe).
# aarch64 (Jetson) must use the system TensorRT 8.x headers. The bundled
# .local_tensorrt tree is x86 TensorRT 11; putting it on -I shadows
# /usr/include/aarch64-linux-gnu and the probe/runtime then call TRT 10+
# APIs against libnvinfer.so.8 (SIGSEGV at createExecutionContext, 5fps OpenCV fallback).
set(SF2_TENSORRT_INCLUDE_DIRS
  ${TENSORRT_INCLUDE_DIR}
  /usr/local/cuda/include
  /usr/local/cuda/targets/aarch64-linux/include
)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  list(APPEND SF2_TENSORRT_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/include
    ${CMAKE_CURRENT_SOURCE_DIR}/.local_cuda/extract/usr/local/cuda-12.9/targets/x86_64-linux/include
    ${CMAKE_CURRENT_SOURCE_DIR}/.local_cuda/extract_crt/usr/local/cuda-12.9/targets/x86_64-linux/include
    $ENV{CONDA_PREFIX}/lib/python3.11/site-packages/nvidia/cuda_runtime/include
  )
endif()

if(NOT Eigen3_FOUND)
  find_path(
    EIGEN3_INCLUDE_DIR
    NAMES Eigen/Dense
    HINTS
      "$ENV{CONDA_PREFIX}/include/eigen3"
      /usr/include/eigen3
      /usr/local/include/eigen3
  )
  if(NOT EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen3 headers were not found")
  endif()
endif()

if(YAML_CPP_LIBRARY)
  set(YAML_CPP_TARGET ${YAML_CPP_LIBRARY})
elseif(TARGET yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp)
else()
  set(YAML_CPP_TARGET ${YAML_CPP_LIBRARIES})
endif()

# Runtime RPATHs for bundled TensorRT/Galaxy shared libraries.
set(SF2_RUNTIME_RPATHS "")
if(SF2_HAVE_TENSORRT AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  list(APPEND SF2_RUNTIME_RPATHS "${CMAKE_CURRENT_SOURCE_DIR}/.local_tensorrt/lib")
endif()
if(GALAXYSDK_FOUND)
  get_filename_component(GALAXYSDK_LIBRARY_DIR ${GalaxySDK_LIBRARY} DIRECTORY)
  list(APPEND SF2_RUNTIME_RPATHS ${GALAXYSDK_LIBRARY_DIR})
else()
  message(WARNING "Galaxy SDK headers not found. Daheng camera support will use OpenCV fallback.")
endif()
if(NOT SF2_HAVE_TENSORRT)
  message(WARNING "TensorRT headers/libs not found. Detector engine support will be disabled.")
endif()
list(REMOVE_DUPLICATES SF2_RUNTIME_RPATHS)

# INTERFACE target carrying the dependencies common to every module:
# the project-root include path, OpenCV, yaml-cpp and Eigen.
add_library(sf2_common INTERFACE)
target_include_directories(
  sf2_common
  INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${OpenCV_INCLUDE_DIRS}
    ${YAML_CPP_INCLUDE_DIR}
)
target_link_libraries(sf2_common INTERFACE ${OpenCV_LIBS} ${YAML_CPP_TARGET})
if(Eigen3_FOUND)
  target_link_libraries(sf2_common INTERFACE Eigen3::Eigen)
else()
  target_include_directories(sf2_common INTERFACE ${EIGEN3_INCLUDE_DIR})
endif()

add_library(gimbal_v3_lite_wire STATIC shared/gimbal_protocol/gimbal_v3_lite_wire.c)
set_target_properties(gimbal_v3_lite_wire PROPERTIES
  C_STANDARD 11
  C_STANDARD_REQUIRED YES
  C_EXTENSIONS NO
)
target_include_directories(
  gimbal_v3_lite_wire PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/shared/gimbal_protocol)

add_subdirectory(third_party/serial)

# Module libraries, ordered so that each library's dependencies are defined first.
add_subdirectory(tools)
add_subdirectory(protocol)
add_subdirectory(tasks/auto_aim)
add_subdirectory(vision)
add_subdirectory(io)
add_subdirectory(tracking)
add_subdirectory(app)
add_subdirectory(src)

if(SF2_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
