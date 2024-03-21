cmake_minimum_required(VERSION 3.8)
project(allegro_hand_simulation)

find_package(ament_cmake_auto REQUIRED)
find_package(ament_cmake_pal QUIET)

ament_auto_find_build_dependencies()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(gazebo_msgs REQUIRED)
  find_package(rcl_interfaces REQUIRED)

  # allegro_test
  ament_add_gtest_executable(allegro_gazebo_test
    test/allegro_gazebo_test.cpp
  )
  ament_target_dependencies(allegro_gazebo_test
    launch_testing_ament_cmake
    rclcpp
    sensor_msgs
    gazebo_msgs
    rcl_interfaces
  )

  install(
    TARGETS allegro_gazebo_test
    DESTINATION share/${PROJECT_NAME}/test
  )

  add_launch_test(
    test/allegro_gazebo_test.launch.py
  )
endif()

ament_auto_package(INSTALL_TO_SHARE launch config)
