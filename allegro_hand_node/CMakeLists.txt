cmake_minimum_required(VERSION 3.8)
project(allegro_hand_node)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/allegro_hand_node.cpp
)

rclcpp_components_register_nodes(${PROJECT_NAME} "allegro_hand_node::AllegroHandNode")

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gtest(test_load_allegro_hand_node
    test/test_load_allegro_hand_node.cpp
  )

  ament_auto_add_gmock(test_allegro_hand_node
    test/test_allegro_hand_node.cpp
  )
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
