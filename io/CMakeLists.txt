add_library(sf2_io STATIC
  clock_sync_estimator.cpp
  daheng_camera.cpp
  gimbal_v3_lite_runtime_link.cpp
  gimbal_v3_lite_link.cpp
)
target_link_libraries(sf2_io PUBLIC sf2_common sf2_protocol sf2_tools serial)

if(GALAXYSDK_FOUND)
  target_include_directories(sf2_io PRIVATE ${GalaxySDK_INCLUDE_DIRS})
  target_link_directories(sf2_io PRIVATE ${GalaxySDK_LIBRARY_DIR})
  target_link_libraries(sf2_io PRIVATE ${GalaxySDK_LIBRARIES})
  target_compile_definitions(sf2_io PRIVATE SF2_HAVE_GALAXY=1)
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
  set(_sf2_hik_arch "arm64")
else()
  set(_sf2_hik_arch "amd64")
endif()
set(_sf2_hik_inc "${CMAKE_SOURCE_DIR}/third_party/hikrobot/include")
set(_sf2_hik_lib "${CMAKE_SOURCE_DIR}/third_party/hikrobot/lib/${_sf2_hik_arch}/libMvCameraControl.so")
if(EXISTS "${_sf2_hik_inc}/MvCameraControl.h" AND EXISTS "${_sf2_hik_lib}")
  target_include_directories(sf2_io PRIVATE "${_sf2_hik_inc}")
  target_link_libraries(sf2_io PRIVATE "${_sf2_hik_lib}")
  target_compile_definitions(sf2_io PRIVATE SF2_HAVE_HIKROBOT=1)
endif()
