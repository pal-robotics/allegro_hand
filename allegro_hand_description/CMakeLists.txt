cmake_minimum_required(VERSION 2.8.3)
project(allegro_hand_description)

find_package(catkin REQUIRED)

# Declare a package.
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES handover_viz
#  CATKIN_DEPENDS other_catkin_pkg
#  DEPENDS python-scipy python-matplotlib
)

#############
## Install ##
#############

foreach(dir config launch meshes robots scripts urdf worlds)
    install(DIRECTORY ${dir}/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
endforeach(dir)


catkin_install_python(PROGRAMS scripts/detect_pcan.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
