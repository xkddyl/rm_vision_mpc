cmake_minimum_required(VERSION 3.10)
project(rm_serial_driver)

## Use C++17 (required by the vendored TinyMPC library)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

set(TINYMPC_VENDOR_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../vendor/TinyMPC"
)
if(NOT EXISTS "${TINYMPC_VENDOR_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "TinyMPC source not found at ${TINYMPC_VENDOR_DIR}")
endif()
add_subdirectory(
  "${TINYMPC_VENDOR_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/tinympc_vendor_build"
  EXCLUDE_FROM_ALL
)
# The upstream examples compile cleanly with default warnings, while its current
# ADMM source leaves four adaptive-rho temporaries unused. Keep this suppression
# local to the vendored target; project code remains -Wall -Werror.
target_compile_options(tinympcstatic PRIVATE -w)

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/rm_serial_driver.cpp
  src/mpc_planner.cpp
  src/crc.cpp
)
target_link_libraries(${PROJECT_NAME} tinympcstatic)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_serial_driver::RMSerialDriver
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  enable_testing()
  add_executable(los_hold_reference_test test/test_los_hold.cpp src/mpc_planner.cpp)
  target_link_libraries(los_hold_reference_test tinympcstatic)
  target_include_directories(los_hold_reference_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(los_hold_reference_test PRIVATE -UNDEBUG)
  add_test(NAME los_hold_reference_test COMMAND los_hold_reference_test)
  add_executable(mpc_reference_state_test test/test_mpc_reference_state.cpp src/mpc_planner.cpp)
  target_link_libraries(mpc_reference_state_test tinympcstatic)
  target_include_directories(mpc_reference_state_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(mpc_reference_state_test PRIVATE -UNDEBUG)
  add_test(NAME mpc_reference_state_test COMMAND mpc_reference_state_test)
  add_executable(mpc_feedback_origin_test test/test_mpc_feedback_origin.cpp src/mpc_planner.cpp)
  target_link_libraries(mpc_feedback_origin_test tinympcstatic)
  target_include_directories(mpc_feedback_origin_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(mpc_feedback_origin_test PRIVATE -UNDEBUG)
  add_test(NAME mpc_feedback_origin_test COMMAND mpc_feedback_origin_test)
  add_executable(mpc_diagnostics_test test/test_mpc_diagnostics.cpp src/mpc_planner.cpp src/crc.cpp)
  target_link_libraries(mpc_diagnostics_test tinympcstatic)
  target_include_directories(mpc_diagnostics_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(mpc_diagnostics_test PRIVATE -UNDEBUG)
  add_test(NAME mpc_diagnostics_test COMMAND mpc_diagnostics_test)
  add_executable(aim_reference_test test/test_aim_reference.cpp)
  target_include_directories(aim_reference_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(aim_reference_test PRIVATE -UNDEBUG)
  add_test(NAME aim_reference_test COMMAND aim_reference_test)
  add_executable(detection_freshness_gate_test test/test_detection_freshness_gate.cpp)
  target_include_directories(
    detection_freshness_gate_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(detection_freshness_gate_test PRIVATE -UNDEBUG)
  add_test(NAME detection_freshness_gate_test COMMAND detection_freshness_gate_test)
  add_executable(target_yaw_rate_guard_test test/test_target_yaw_rate_guard.cpp)
  target_include_directories(
    target_yaw_rate_guard_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(target_yaw_rate_guard_test PRIVATE -UNDEBUG)
  add_test(NAME target_yaw_rate_guard_test COMMAND target_yaw_rate_guard_test)
  add_executable(serial_packet_stream_test
    test/test_packet_stream_standalone.cpp
    src/mpc_planner.cpp
    src/crc.cpp
  )
  target_link_libraries(serial_packet_stream_test tinympcstatic)
  target_include_directories(serial_packet_stream_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  # The standalone regression uses assert, including in Release builds.
  target_compile_options(serial_packet_stream_test PRIVATE -UNDEBUG)
  add_test(NAME serial_packet_stream_test COMMAND serial_packet_stream_test)
  add_executable(world_trajectory_contract_test
    test/test_world_trajectory_contract.cpp src/crc.cpp)
  target_include_directories(world_trajectory_contract_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_options(world_trajectory_contract_test PRIVATE -UNDEBUG)
  add_test(NAME world_trajectory_contract_test COMMAND world_trajectory_contract_test)

  add_executable(tinympc_benchmark
    tools/tinympc_benchmark.cpp
    src/mpc_planner.cpp
  )
  target_link_libraries(tinympc_benchmark tinympcstatic)
  target_include_directories(tinympc_benchmark PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_options(tinympc_benchmark PRIVATE -UNDEBUG)

  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
  )
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
