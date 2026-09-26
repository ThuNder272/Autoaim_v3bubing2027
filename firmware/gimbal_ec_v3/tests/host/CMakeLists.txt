cmake_minimum_required(VERSION 3.16)
project(gimbal_v3_firmware_host_tests LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()
find_package(GTest REQUIRED)
include(GoogleTest)

get_filename_component(REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)

add_library(v3_protocol_host STATIC
  "${REPOSITORY_ROOT}/shared/gimbal_protocol/gimbal_v3_wire.c"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c"
)
target_include_directories(v3_protocol_host PUBLIC
  "${REPOSITORY_ROOT}/shared/gimbal_protocol"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Inc"
)
target_include_directories(v3_protocol_host PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}"
)
target_compile_definitions(v3_protocol_host PRIVATE
  V3_MAILBOX_CRITICAL_HEADER="v3_mailbox_host_critical.h")
target_compile_options(v3_protocol_host PRIVATE -Wall -Wextra -Werror)

add_executable(test_v3_protocol test_v3_protocol.cpp)
target_link_libraries(test_v3_protocol PRIVATE v3_protocol_host GTest::gtest_main)
target_compile_options(test_v3_protocol PRIVATE -Wall -Wextra -Werror)
gtest_discover_tests(test_v3_protocol)

add_executable(test_v3_mailbox test_v3_mailbox.cpp)
target_include_directories(test_v3_mailbox PRIVATE
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Inc"
)
target_link_libraries(test_v3_mailbox PRIVATE v3_protocol_host GTest::gtest_main)
target_compile_options(test_v3_mailbox PRIVATE -Wall -Wextra -Werror)
gtest_discover_tests(test_v3_mailbox)

add_executable(test_v3_aim_world
  test_v3_aim_world.cpp
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3AimWorld.c"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3McuTime.c"
)
target_include_directories(test_v3_aim_world PRIVATE
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Inc"
)
target_link_libraries(test_v3_aim_world PRIVATE GTest::gtest_main m)
target_compile_options(test_v3_aim_world PRIVATE -Wall -Wextra -Werror)
gtest_discover_tests(test_v3_aim_world TEST_PREFIX "v3_aim_world.")

add_executable(test_v3_aim_control
  test_v3_aim_control.cpp
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3AimControl.c"
)
target_include_directories(test_v3_aim_control PRIVATE
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Inc"
  "${REPOSITORY_ROOT}/shared/gimbal_protocol"
)
target_link_libraries(test_v3_aim_control PRIVATE GTest::gtest_main m)
target_compile_options(test_v3_aim_control PRIVATE -Wall -Wextra -Werror)
gtest_discover_tests(test_v3_aim_control TEST_PREFIX "v3_aim_control.")

add_executable(test_v3_scheduler
  test_v3_scheduler.cpp
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3EpochReset.c"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3AimWorld.c"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3AimControl.c"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Src/V3GimbalOwnership.c"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/Library/Src/UART_miniPC.c"
)
target_include_directories(test_v3_scheduler PRIVATE
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/App/Inc"
  "${REPOSITORY_ROOT}/firmware/gimbal_ec_v3/Library/Inc"
  "${REPOSITORY_ROOT}/shared/gimbal_protocol"
)
target_compile_definitions(test_v3_scheduler PRIVATE V3_UART_HOST_TEST=1)
target_link_libraries(test_v3_scheduler PRIVATE v3_protocol_host GTest::gtest_main)
target_compile_options(test_v3_scheduler PRIVATE -Wall -Wextra -Werror)
gtest_discover_tests(test_v3_scheduler TEST_PREFIX "v3_scheduler.")
