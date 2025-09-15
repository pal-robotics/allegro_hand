^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_simulation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.9.0 (2025-09-15)
------------------
* Fix ament_auto warning about headers install destination
* Contributors: Noel Jimenez

1.8.0 (2025-07-08)
------------------

1.7.0 (2025-06-18)
------------------

1.6.0 (2025-05-28)
------------------

1.5.1 (2025-04-11)
------------------

1.5.0 (2025-04-10)
------------------
* Remove pm2 from launch file
* Contributors: Aina

1.4.4 (2025-04-03)
------------------

1.4.3 (2025-04-01)
------------------

1.4.2 (2025-03-25)
------------------

1.4.1 (2025-03-17)
------------------

1.4.0 (2025-03-03)
------------------

1.3.0 (2025-01-16)
------------------

1.2.0 (2024-10-07)
------------------
* Update changelogs
* Contributors: Aina

1.1.0 (2024-09-25)
------------------
* Merge branch 'feat/bhand_controller' into 'main'
  bhand controller
  See merge request device/allegro_hand!19
* change rviz related files to the description package
* change play_motion2 launch file from simulation pkg to description
* add gazebo
* Merge branch 'fix/add_slash_to_nodes' into 'main'
  Add slash to node names on parameter files
  See merge request device/allegro_hand!32
* Add slash to node names on parameter files
* Contributors: Aina, Aina Irisarri, Jordan Palacios, Noel Jimenez

1.0.0 (2024-08-01)
------------------
* Merge branch 'fix/launch_pal' into 'main'
  fix common args import
  See merge request device/allegro_hand!25
* fix common args import
* Merge branch 'air/fix/robot_state_publisher' into 'main'
  fix robot description bug
  See merge request device/allegro_hand!20
* fix robot description bug
* Merge branch 'rm_test' into 'main'
  comment test for now
  See merge request device/allegro_hand!18
* comment test for now
* Merge branch 'fix/mirror_left_hand' into 'main'
  Interface names now match the ones in the urdf
  See merge request device/allegro_hand!16
* new pids & launch files fixes
* real hand launch file & allegro hand pluging added
* add chain_pid launch file
* tmp
* solve tests
* add pid controllers
* add pid_controllers arg
* Merge branch 'feat/open_close_test' into 'main'
  open close test
  See merge request device/allegro_hand!13
* add new CommonArgs for use_sim_time
* add open & close hand tests
* add pm2 into the gazebo launch file and use_sim_time as arg
* add motions, motion planner file & pm2 launch file
* add pm2 and a comment for the gazebo model path
* add test on clong and opening hand
* delete unnecessary model_path definition
* Merge branch 'feat/controllers' into 'main'
  Add controllers in gazebo simulation
  See merge request device/allegro_hand!12
* add explanation comment
* delete print test
* delete unnecessary condition
* change test name
* delete models & adding the gazebo model path
* add the check position joint
* add models on the gazebo env var
* add models needed
* add check_first_position on joint_states
* avoid same name nodes
* delete unnecessary find dependencies
* add tests && their dependencies
* changing gazebo_ros to pal_gazebo_worlds
* add robot_state_publisher dependency
* change launch structure & add spawner in a different launch file
* add test for simulation
* update dependencies & linters
* update names, add join_state_broadcaster & fix collision
* launch controllers with the gazebo simulation
* Merge branch 'simulation_package' into 'main'
  create simulation package
  See merge request device/allegro_hand!11
* linters
* create simulation package & changing config and launch files and dependencies
* Contributors: Aina, Aina Irisarri, Jordan Palacios
