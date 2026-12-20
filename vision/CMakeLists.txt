add_library(sf2_vision STATIC
  yolo_detector.cpp
  tensorrt_runner.cpp
)
target_link_libraries(sf2_vision PUBLIC sf2_common)

if(SF2_USE_OV_RUNTIME)
  target_link_libraries(sf2_vision PUBLIC openvino::runtime)
  target_compile_definitions(sf2_vision PUBLIC SF2_USE_OV_RUNTIME=1)
endif()

if(SF2_HAVE_TENSORRT)
  target_include_directories(sf2_vision PRIVATE ${SF2_TENSORRT_INCLUDE_DIRS})
  target_link_libraries(sf2_vision PRIVATE
    ${TENSORRT_LIBRARY}
    ${TENSORRT_PLUGIN_LIBRARY}
    ${CUDA_RUNTIME_LIBRARY}
  )
  target_compile_definitions(sf2_vision PRIVATE SF2_HAVE_TENSORRT=1)
endif()
