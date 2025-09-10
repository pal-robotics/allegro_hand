cmake_minimum_required(VERSION 3.8)
project(allegro_hand_controller)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/allegro_hand_controller.cpp
  src/allegro_hand_controller_cartesian.cpp
  src/allegro_hand_controller_cartesian_simulation.cpp


)

ament_auto_add_executable(allegro_hand_publisher
  src/allegro_hand_publisher.cpp
)

ament_auto_add_executable(grasp_demo
  src/allegro_hand_publisher_cartesian.cpp
)

ament_auto_add_executable(grasp_demo_joint
  src/allegro_hand_publisher_joint.cpp
)

ament_auto_add_executable(allegro_hand_interactive_marker
  src/interactive_marker_allegro.cpp
)

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()
  find_package(resource_retriever REQUIRED)
  file(COPY test/urdf DESTINATION ${CMAKE_CURRENT_BINARY_DIR})
  add_definitions(-DTEST_FILES_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/test/urdf")

  # allegro_hand test
  ament_auto_add_gtest(allegro_hand_controller_test
    test/allegro_hand_controller_test.cpp
  )
  ament_target_dependencies(allegro_hand_controller_test
  rclcpp
  rclcpp_action
)


endif()

generate_parameter_library(${PROJECT_NAME}_parameters
  src/allegro_hand_controller_parameters.yaml
)

target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_parameters)

install(TARGETS
  ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)
pluginlib_export_plugin_description_file(controller_interface allegro_hand_controller.xml)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR INSTALL_TO_SHARE test test/urdf config)
