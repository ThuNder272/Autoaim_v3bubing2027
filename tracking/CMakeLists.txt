add_library(sf2_tracking STATIC
  absolute_aim_reference.cpp
  auto_aim_bridge.cpp
  bridge_config.cpp
  detection_adapter.cpp
  fire_controller.cpp
  polygon_utils.cpp
)
target_link_libraries(sf2_tracking PUBLIC
  sf2_common
  sf2_auto_aim
  sf2_vision
  sf2_io
  sf2_protocol
  sf2_tools
)
