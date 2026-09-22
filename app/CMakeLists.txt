add_library(sf2_app STATIC
  yaw_continuity.cpp
  runtime.cpp
  v3_command_publisher.cpp
  uart_command_policy.cpp
  uart_diagnostics.cpp
  frame_trace.cpp
  session_recorder.cpp
  display.cpp
  latency_plot.cpp
  profiler.cpp
)
target_link_libraries(sf2_app PUBLIC
  sf2_common
  sf2_io
  sf2_tracking
  sf2_vision
  sf2_protocol
)
