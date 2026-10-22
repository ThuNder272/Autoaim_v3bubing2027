add_executable(sf2_main main.cpp)
target_link_libraries(sf2_main PRIVATE sf2_app)

add_executable(sf2_detector_bench detector_bench.cpp)
target_link_libraries(sf2_detector_bench PRIVATE sf2_vision sf2_io)
set_target_properties(sf2_detector_bench PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

# Keep binaries at the top of the build tree so existing run scripts
# (run_sf2.sh / run_sf2_x86.sh expecting <build>/sf2_main) keep working.
set_target_properties(sf2_main PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

if(SF2_RUNTIME_RPATHS)
  set_target_properties(
    sf2_main PROPERTIES
      BUILD_RPATH "${SF2_RUNTIME_RPATHS}"
      INSTALL_RPATH "${SF2_RUNTIME_RPATHS}"
  )
endif()

if(SF2_HAVE_TENSORRT)
  add_executable(sf2_trt_probe trt_probe.cpp)
  set_target_properties(sf2_trt_probe PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
  target_include_directories(sf2_trt_probe PRIVATE ${SF2_TENSORRT_INCLUDE_DIRS})
  target_link_libraries(
    sf2_trt_probe
    PRIVATE
      ${TENSORRT_LIBRARY}
      ${TENSORRT_PLUGIN_LIBRARY}
      ${CUDA_RUNTIME_LIBRARY}
  )
  target_compile_definitions(sf2_trt_probe PRIVATE SF2_HAVE_TENSORRT=1)
  if(SF2_RUNTIME_RPATHS)
    set_target_properties(
      sf2_trt_probe PROPERTIES
        BUILD_RPATH "${SF2_RUNTIME_RPATHS}"
        INSTALL_RPATH "${SF2_RUNTIME_RPATHS}"
    )
  endif()
endif()

# 相机标定采图工具(见 src/calib_capture.cpp 头部注释)。
add_executable(sf2_calib_capture calib_capture.cpp)
set_target_properties(sf2_calib_capture PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
target_link_libraries(sf2_calib_capture PRIVATE sf2_io)
