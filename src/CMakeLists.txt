add_executable(sf2_main main.cpp)
target_link_libraries(sf2_main PRIVATE sf2_app)

# EC 执行特性台架探针(死区/增益测量,见 src/ec_probe.cpp 头部注释)。
add_executable(sf2_ec_probe ec_probe.cpp)
set_target_properties(sf2_ec_probe PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
target_link_libraries(sf2_ec_probe PRIVATE sf2_io)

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
