cmake_minimum_required(VERSION 3.8)
project(allegro_hand_description)

find_package(ament_cmake_auto REQUIRED)
find_package(ament_cmake_pal QUIET)

ament_auto_find_build_dependencies()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR INSTALL_TO_SHARE meshes robots urdf gazebo ros2_control launch config)
