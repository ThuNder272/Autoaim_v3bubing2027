add_library(sf2_tools STATIC
  math_tools.cpp
  trajectory.cpp
  extended_kalman_filter.cpp
)
target_link_libraries(sf2_tools PUBLIC sf2_common)

add_executable(v3_ec_simulator
  v3_ec_simulator.cpp
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Src/V3AimWorld.c
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Src/V3AimControl.c
)
target_include_directories(v3_ec_simulator PRIVATE
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Inc
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/tests/host
  ${CMAKE_SOURCE_DIR}/shared/gimbal_protocol
)
target_compile_definitions(v3_ec_simulator PRIVATE
  V3_MAILBOX_CRITICAL_HEADER="v3_mailbox_host_critical.h"
)
target_compile_options(v3_ec_simulator PRIVATE -Wall -Wextra -Werror)
target_link_libraries(v3_ec_simulator PRIVATE gimbal_v3_wire m)
set_target_properties(v3_ec_simulator PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)
