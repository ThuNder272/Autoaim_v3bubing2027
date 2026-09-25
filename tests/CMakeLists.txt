# Prefer a system-installed GoogleTest; fall back to fetching it.
find_package(GTest QUIET)
if(NOT GTest_FOUND)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()

# add_sf2_test(<name> <libs...>) builds tests/<name>.cpp and registers it.
function(add_sf2_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE GTest::gtest_main ${ARGN})
  add_test(NAME ${name} COMMAND ${name})
endfunction()

# Sanity test to verify the test infrastructure links and runs.
add_sf2_test(test_sanity)
add_sf2_test(test_outpost_direction sf2_auto_aim)
add_sf2_test(test_outpost_config sf2_tracking)
add_sf2_test(test_outpost_target sf2_auto_aim)
add_sf2_test(test_outpost_tracker_lock sf2_auto_aim)
add_sf2_test(test_ekf_nis sf2_tools)
add_sf2_test(test_trajectory sf2_tools)
add_sf2_test(test_ballistic_config sf2_tracking)
add_sf2_test(test_armor_association sf2_auto_aim)
add_sf2_test(test_sequential_update sf2_auto_aim)
add_sf2_test(test_uart_protocol sf2_protocol)
add_sf2_test(test_uart_stream_parser sf2_protocol)
add_sf2_test(test_gimbal_v3_wire gimbal_v3_wire)
add_sf2_test(test_gimbal_v3_stream_parser gimbal_v3_wire)
add_sf2_test(test_gimbal_v3_cpp sf2_protocol)
add_sf2_test(test_clock_sync_estimator sf2_io)
add_sf2_test(test_gimbal_v3_link_pty sf2_io util)
add_sf2_test(test_uart_link_pty sf2_io util)
add_sf2_test(test_uart_command_policy sf2_app)
add_sf2_test(test_uart_diagnostics sf2_app)
add_sf2_test(test_gimbal_frame_ekf sf2_auto_aim)
add_sf2_test(test_aim_world_ekf sf2_auto_aim)
add_sf2_test(test_bridge_pose_lifecycle sf2_tracking)
add_sf2_test(test_aim_pixel_center sf2_tracking)
add_sf2_test(test_absolute_aim_reference sf2_tracking)
add_sf2_test(test_absolute_aim_trajectory sf2_tracking)
target_sources(test_absolute_aim_trajectory PRIVATE
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Src/V3AimControl.c
)
target_include_directories(test_absolute_aim_trajectory PRIVATE
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Inc
  ${CMAKE_SOURCE_DIR}/shared/gimbal_protocol
)
add_sf2_test(test_fire_controller sf2_tracking)
add_sf2_test(test_v3_config sf2_tracking)
add_sf2_test(test_v3_runtime_policy sf2_app util)
add_sf2_test(test_v3_end_to_end_pty sf2_protocol util)
target_include_directories(test_v3_end_to_end_pty PRIVATE
  ${CMAKE_SOURCE_DIR}/firmware/gimbal_ec_v3/App/Inc
)
target_compile_definitions(test_v3_end_to_end_pty PRIVATE
  V3_EC_SIMULATOR_PATH="$<TARGET_FILE:v3_ec_simulator>"
)
add_dependencies(test_v3_end_to_end_pty v3_ec_simulator)

# Unit tests are added here as modules are split out (see plan phases 1-4):
#   add_sf2_test(test_math_tools        sf2_tools)
#   add_sf2_test(test_tracker_state     sf2_auto_aim)
#   add_sf2_test(test_target_selector   sf2_auto_aim)
#   add_sf2_test(test_pnp_solver        sf2_auto_aim)
#   add_sf2_test(test_hold_controller   sf2_app)
#   add_sf2_test(test_aim_selector      sf2_tracking)
#   add_sf2_test(test_preview_selector  sf2_tracking)
