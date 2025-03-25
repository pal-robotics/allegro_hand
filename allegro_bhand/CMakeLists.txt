cmake_minimum_required(VERSION 3.8)
project(allegro_bhand)

find_package(ament_cmake REQUIRED)

#############
## Install ##
#############

install(
  DIRECTORY include/
  DESTINATION include
)

# install library to lib directory
install(
  DIRECTORY lib/
  DESTINATION lib
)

install(
  DIRECTORY libBHand_64/lib/
  DESTINATION libBHand_64/lib
)

ament_export_include_directories(
  include
)

ament_export_libraries(
  BHand
)

ament_package()
