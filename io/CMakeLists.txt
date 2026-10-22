add_library(sf2_io STATIC
  clock_sync_estimator.cpp
  daheng_camera.cpp
  gimbal_v3_lite_runtime_link.cpp
  gimbal_v3_lite_link.cpp
)
target_link_libraries(sf2_io PUBLIC sf2_common sf2_protocol sf2_tools serial)

if(GALAXYSDK_FOUND)
  target_include_directories(sf2_io PRIVATE ${GalaxySDK_INCLUDE_DIRS})
  target_link_directories(sf2_io PRIVATE ${GALAXYSDK_LIBRARY_DIR})
  target_link_libraries(sf2_io PRIVATE ${GalaxySDK_LIBRARIES})
  target_compile_definitions(sf2_io PRIVATE SF2_HAVE_GALAXY=1)
endif()
