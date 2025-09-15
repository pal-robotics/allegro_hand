^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_node
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.9.0 (2025-09-15)
------------------
* Fix deprecated realtime publisher function
* Fix ament_auto warning about headers install destination
* Contributors: Isaac Acevedo, Noel Jimenez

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

1.4.2 (2025-03-25)
------------------

1.4.1 (2025-03-17)
------------------

1.4.0 (2025-03-03)
------------------
* Added temperature states to diagnostics
* Driver now reports hand temperature states
* Contributors: Jordan Palacios

1.3.0 (2025-01-16)
------------------
* Fix deprecated headers
* Contributors: Noel Jimenez

1.2.0 (2024-10-07)
------------------
* Update changelogs
* Contributors: Aina

1.1.0 (2024-09-25)
------------------

1.0.0 (2024-08-01)
------------------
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
* Merge branch 'feat/node_testing' into 'main'
  Add tests for allegro node
  See merge request device/allegro_hand!9
* Tests for joint_commands subscriber
* Tests for joint_states publisher
* Check driver is being called in activate test
* Adding tests for node
* Merge branch 'feat/set_can_device' into 'main'
  Set can device
  See merge request device/allegro_hand!8
* Use parameter to set can device in node
* Merge branch 'feat/node_rt_thread' into 'main'
  Run the node in a real-time thread
  See merge request device/allegro_hand!5
* Running update loop in a real-time thread
* Encapsulating publisher and subscriber preparation
* Merge branch 'feat/node_period' into 'main'
  Parametrize node period
  See merge request device/allegro_hand!4
* Parametrize period
* Allow undeclared parameters and parameters overrides
* Merge branch 'feat/driver_node' into 'main'
  Driver and simple node for controlling the hand in torque
  See merge request device/allegro_hand!1
* Refactoring how to refer to the state and command hand data
* Added driver tests
* Finger torque commands
  Torque control validated in the hand
* Finger position commands
* Publish fingers joint positions
* Node now makes use of the driver
* Instancing driver in the node
* Adding allegro_hand_node skelleton package
* Contributors: Jordan Palacios
