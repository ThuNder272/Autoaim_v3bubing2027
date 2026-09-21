add_library(sf2_tools STATIC
  math_tools.cpp
  trajectory.cpp
  extended_kalman_filter.cpp
)
target_link_libraries(sf2_tools PUBLIC sf2_common)
