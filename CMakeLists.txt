cmake_minimum_required(VERSION 3.16)
project(arm6_moveit)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

# the forward-kinematics model is a header and nothing else, so a test can use it without ROS in the way
add_library(arm6_fk INTERFACE)
target_include_directories(arm6_fk INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(plan_and_execute src/plan_and_execute.cpp)
target_link_libraries(plan_and_execute arm6_fk)
ament_target_dependencies(plan_and_execute rclcpp geometry_msgs std_msgs moveit_core moveit_ros_planning_interface)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config urdf srdf DESTINATION share/${PROJECT_NAME})
install(TARGETS plan_and_execute DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fk test/test_fk.cpp)
  target_link_libraries(test_fk arm6_fk)

  find_package(launch_testing_ament_cmake REQUIRED)
  # no APPEND_ENV here: the runner already sets RCUTILS_LOGGING_BUFFERED_STREAM, and appending it
  # again produced the value ":1" twice, which broke rcutils' logging initialisation and took the
  # demo node down with "rcl node's context is invalid" before it ever planned anything
  add_launch_test(test/test_plan_and_execute.py
    TIMEOUT 180)
endif()

ament_package()
