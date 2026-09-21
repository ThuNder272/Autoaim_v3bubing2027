add_library(sf2_auto_aim STATIC
  armor.cpp
  solver.cpp
  target.cpp
  tracker.cpp
  aimer.cpp
  outpost_direction_estimator.cpp
)
target_include_directories(sf2_auto_aim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sf2_auto_aim PUBLIC sf2_common sf2_tools)
