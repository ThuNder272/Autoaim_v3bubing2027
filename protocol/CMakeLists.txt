add_library(sf2_protocol STATIC
  armor_packet.cpp
  ec_uart_protocol.cpp
  ec_uart_stream_parser.cpp
  gimbal_v3.cpp
)
target_link_libraries(sf2_protocol PUBLIC sf2_common gimbal_v3_wire)
