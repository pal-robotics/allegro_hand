cmake_minimum_required(VERSION 3.8)
project(allegro_hand_controller)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/allegro_hand_controller.cpp
)

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()
endif()

generate_parameter_library(allegro_hand_controller_parameters
  src/allegro_hand_controller_parameters.yaml
)

target_link_libraries(allegro_hand_controller ${rbdl_vendor_LIBRARIES} allegro_hand_controller_parameters)


ament_auto_package()
