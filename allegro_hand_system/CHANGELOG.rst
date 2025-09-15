^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_system
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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

1.4.4 (2025-04-03)
------------------

1.4.3 (2025-04-01)
------------------
* Fix get_value warning from ros2 sync
* Contributors: Aina

1.4.2 (2025-03-25)
------------------

1.4.1 (2025-03-17)
------------------

1.4.0 (2025-03-03)
------------------
* Get hardware parameters before using them
* Fix hardware_interface deprecation warnings
* Fix variable name to 'name\_'
* Remove invalid test on init
* Add node_name to match convention for RtDeviceManager
* Delete redundant funcion
* Add configuration on the test_read
* Register statistics
* Add node initialization for tests
* Add allegro hand statistic for temperature
* Added temperature states to diagnostics
* Driver now reports hand temperature states
* Contributors: Aina, Jordan Palacios, Noel Jimenez

1.3.0 (2025-01-16)
------------------
* Specify right hand in test
* Add condition to fix when no side
* Add suffix side on joint_prefix
* Contributors: Aina

1.2.0 (2024-10-07)
------------------
* Update changelogs
* Contributors: Aina

1.1.0 (2024-09-25)
------------------

1.0.0 (2024-08-01)
------------------
* Merge branch 'fix/allegro_diagnostics' into 'main'
  Fix spinning diagnostic node
  See merge request device/allegro_hand!29
* add runner thread
* fix spinning diagnostic node
* Merge branch 'feat/servo_on_recovery' into 'main'
  Check responsiveness and servo on recovery
  See merge request device/allegro_hand!23
* Driver now requires a ros clock
  Used for logging
* Use an alias for the clock and time_point
* Merge branch 'feat/add_diagnostics' into 'main'
  Add diagnostics
  See merge request device/allegro_hand!21
* Adding diagnostics to node and system
* Adding getters for retrieved hand information
* Merge branch 'feat/add_heartbeat' into 'main'
  Report the last heartbeat from the allegro hand
  See merge request device/allegro_hand!22
* Driver now reports the last heartbeat from the allegro hand
* Merge branch 'feat/auto_servo_on' into 'main'
  Send servo on automatically
  See merge request device/allegro_hand!17
* Manage and clear faults
* Merge branch 'fix/mirror_left_hand' into 'main'
  Interface names now match the ones in the urdf
  See merge request device/allegro_hand!16
* new pids & launch files fixes
* Not using optional in driver hand commands any more
* Interface names now match the ones in the urdf
  Also added a dummy velocity and effort state interface that always
  report NaN
* Moving driver instatiation to init()
* Merge branch 'fix/remove_position_command_in_system' into 'main'
  Use position commands instead of torque in system
  See merge request device/allegro_hand!10
* Expose torque interface instead of position
* Merge branch 'feat/node_testing' into 'main'
  Add tests for allegro node
  See merge request device/allegro_hand!9
* Fixed typo in class name
* Merge branch 'feat/set_can_device' into 'main'
  Set can device
  See merge request device/allegro_hand!8
* Use hardware info to set can device in system
* Merge branch 'fix/system_node_name' into 'main'
  Use the hardware info name for system node name
  See merge request device/allegro_hand!6
* Use the hardware info name for system node name
* Merge branch 'feat/allegro_system' into 'main'
  ROS2 Allegro System
  See merge request device/allegro_hand!3
* Tests for allegro_hand_system. Driver now has an interface
* System now implements the lifecycle and the state and command interfaces
* Added new allegro_hand_system package
  ROS2 system plugin that depends on allegro_hand_driver.
  Everything else is a placeholder.
* Contributors: Aina, Aina Irisarri, Jordan Palacios
