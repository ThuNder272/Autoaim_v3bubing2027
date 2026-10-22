add_library(sf2_protocol STATIC
  gimbal_v3_lite.cpp
)
target_link_libraries(sf2_protocol PUBLIC sf2_common gimbal_v3_lite_wire)
