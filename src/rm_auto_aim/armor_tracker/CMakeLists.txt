cmake_minimum_required(VERSION 3.10)
project(armor_tracker)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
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

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_auto_aim::ArmorTrackerNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
    ament_cmake_cpplint
  )
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_measurement_noise test/test_measurement_noise.cpp)
  target_include_directories(test_measurement_noise PRIVATE include)

  ament_add_gtest(test_confidence_ekf test/test_confidence_ekf.cpp)
  target_link_libraries(test_confidence_ekf ${PROJECT_NAME})

  ament_add_gtest(test_tracker_initialization test/test_tracker_initialization.cpp)
  ament_target_dependencies(test_tracker_initialization auto_aim_interfaces)
  target_link_libraries(test_tracker_initialization ${PROJECT_NAME})
endif()

#############
## Install ##
#############

ament_auto_package()
