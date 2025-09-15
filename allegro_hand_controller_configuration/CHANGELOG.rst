^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_controller_configuration
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.9.0 (2025-09-15)
------------------
* Fix ament_auto warning about headers install destination
* Contributors: Noel Jimenez

1.8.0 (2025-07-08)
------------------
* Add diagnostic analyzers
* Contributors: Noel Jimenez

1.7.0 (2025-06-18)
------------------

1.6.0 (2025-05-28)
------------------

1.5.1 (2025-04-11)
------------------

1.5.0 (2025-04-10)
------------------
* Formatting fixes launch files
* Add cartesian simlation controller as default loaded controller
* Adding launch and config for simulation
* Creating launch file for simulation cartesian
* Fixing order fingers
* Launch file for both cartesian and joint
* Fix config cartesian
* Add specific name for controller
* Add side possibility in cartesian controller
* Tuning gain
* Adding cartesian launch
* Adding interactive marker + Cartesian controller
* Add cartesian controller tmp
* Contributors: Aina, vivianamorlando

1.4.4 (2025-04-03)
------------------
* Add allegro hand controller dependency
* Contributors: Aina Irisarri

1.4.3 (2025-04-01)
------------------

1.4.2 (2025-03-25)
------------------

1.4.1 (2025-03-17)
------------------

1.4.0 (2025-03-03)
------------------
* Add head as possible side argument
* Add which hand in libhand configuration controller
* Contributors: Aina

1.3.0 (2025-01-16)
------------------
* Set update_rate for joint_state_broadcaster
* Contributors: Noel Jimenez

1.2.0 (2024-10-07)
------------------
* Update changelogs
* Adding head variable
* Contributors: Aina, vivianamorlando

* Adding head variable
* Contributors: vivianamorlando

1.1.0 (2024-09-25)
------------------
* Merge branch 'feat/bhand_controller' into 'main'
  bhand controller
  See merge request device/allegro_hand!19
* Use controller_type from the controllers config
* update pids
* add libhand for controller
* create a launch file to use libhand controller
* Contributors: Aina, Aina Irisarri, Noel Jimenez

1.0.0 (2024-08-01)
------------------
* Merge branch 'vmo/pids' into 'main'
  Tuning pid gains for real hardware
  See merge request device/allegro_hand!27
* Tuning pid gains for real hardware
* Merge branch 'fix/package_version' into 'main'
  update package version
  See merge request device/allegro_hand!24
* update package version
* Merge branch 'fix/mirror_left_hand' into 'main'
  Interface names now match the ones in the urdf
  See merge request device/allegro_hand!16
* update config file
* new pids & launch files fixes
* add config controller file
* real hand launch file & allegro hand pluging added
* chain controller configuration
* add chain controllers with its yamls
* delete caster joints
* git config for chained contrololers
* modify pids
* add pid controllers
* Merge branch 'feat/controllers' into 'main'
  Add controllers in gazebo simulation
  See merge request device/allegro_hand!12
* add tests && their dependencies
* add test for simulation
* update dependencies & linters
* fix package
* update names, add join_state_broadcaster & fix collision
* Merge branch 'ros2-allegro-simulation' into 'main'
  Ros2 allegro hand description & simulation
  See merge request device/allegro_hand!2
* change joint names in config file
* update dependencies
* update license & CMake
* delete ros launch file & gazebo world
* delete unnecessary packages
* fix tabulations and add all the controllers
* add ros2 control when applying the allegro-hand alone
* add ros2_control & transmission + rename controllers package
* Contributors: Aina, Aina Irisarri, Jordan Palacios, vivianamorlando
