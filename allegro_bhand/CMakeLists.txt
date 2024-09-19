cmake_minimum_required(VERSION 3.8)
project(allegro_bhand)

find_package(ament_cmake REQUIRED)

# NOTE: You can switch to 32 bit if necessary by updating the symbolic link.
find_library(BHAND_LIB
  NAMES BHand
  PATHS lib
)

find_library(BHAND_LIB64
  NAMES BHand
  PATHS libBHand_64/lib
)

#############
## Install ##
#############

install(
  DIRECTORY include/
  DESTINATION include
)

# install library to lib directory
install(
  FILES ${BHAND_LIB}
  DESTINATION lib
)

install(
  FILES ${BHAND_LIB64}
  DESTINATION libBHand_64/lib
)

ament_export_include_directories(
  include
)

ament_export_libraries(
  ${BHAND_LIB}
)

ament_package()
