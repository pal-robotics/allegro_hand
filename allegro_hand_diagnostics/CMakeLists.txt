cmake_minimum_required(VERSION 3.8)
project(allegro_hand_diagnostics)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/allegro_hand_diagnostics.cpp
)

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gmock(test_allegro_hand_diagnostics
    test/test_allegro_hand_diagnostics.cpp
  )
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
