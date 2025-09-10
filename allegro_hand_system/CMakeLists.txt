cmake_minimum_required(VERSION 3.8)
project(allegro_hand_system)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/allegro_hand_system.cpp
)

pluginlib_export_plugin_description_file(hardware_interface allegro_hand_system.xml)

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gtest(test_load_allegro_hand_system
    test/test_load_allegro_hand_system.cpp
  )

  ament_auto_add_gmock(test_allegro_hand_system
    test/test_allegro_hand_system.cpp
  )
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
