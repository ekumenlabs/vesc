cmake_minimum_required(VERSION 3.5)
project(vesc_ackermann)

# Setting C++ standard to 14
if(NOT "${CMAKE_CXX_STANDARD_COMPUTED_DEFAULT}")
  message(STATUS "Changing CXX_STANDARD from C++98 to C++14")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14")
elseif("${CMAKE_CXX_STANDARD_COMPUTED_DEFAULT}" STREQUAL "98")
  message(STATUS "Changing CXX_STANDARD from C++98 to C++14")
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

# nodes library
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/ackermann_to_vesc.cpp
  src/vesc_to_odom.cpp
)

# register nodes as components
rclcpp_components_register_nodes(${PROJECT_NAME}
  "vesc_ackermann::AckermannToVesc"
  "vesc_ackermann::VescToOdom"
)

ament_auto_add_executable(ackermann_to_vesc_node src/ackermann_to_vesc_main.cpp)
ament_auto_add_executable(vesc_to_odom_node src/vesc_to_odom_main.cpp)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_linear_steering_mapping
    test/test_linear_steering_mapping.cpp)
  target_include_directories(test_linear_steering_mapping PRIVATE include)

  ament_add_gtest(test_piecewise_linear_steering_mapping
    test/test_piecewise_linear_steering_mapping.cpp)
  target_include_directories(test_piecewise_linear_steering_mapping
    PRIVATE include)

  ament_add_gtest(test_steering_mapping_factory
    test/test_steering_mapping_factory.cpp)
  target_include_directories(test_steering_mapping_factory PRIVATE include)
  ament_target_dependencies(test_steering_mapping_factory rcl_interfaces rclcpp)
endif()

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
    launch
)
