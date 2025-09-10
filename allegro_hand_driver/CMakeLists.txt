cmake_minimum_required(VERSION 3.8)
project(allegro_hand_driver)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/allegro_hand_driver.cpp
  src/allegro_hand_protocol.cpp
  src/can_socket.cpp
)

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gmock(test_allegro_hand_protocol
    test/test_allegro_hand_protocol.cpp
  )

  ament_auto_add_gmock(test_allegro_hand_driver
    test/test_allegro_hand_driver.cpp
  )
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
