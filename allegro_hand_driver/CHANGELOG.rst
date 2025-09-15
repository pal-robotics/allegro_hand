^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_driver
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
* Add 10s throttle for logging joint temperature issues
* Contributors: Noel Jimenez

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
* Driver now reports hand temperature states
* Contributors: Jordan Palacios

1.3.0 (2025-01-16)
------------------
* Manage different error
* Contributors: Aina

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
* Fixed some uninitialized test arg referees
* Recover periodic data too
* Check for device heartbeat and update the responsiveness status
  When recovering, trigger a new servo on
* Driver now requires a ros clock
  Used for logging
* Use an alias for the clock and time_point
* Better can error reporting
* Merge branch 'feat/add_diagnostics' into 'main'
  Add diagnostics
  See merge request device/allegro_hand!21
* Adding getters for retrieved hand information
* Merge branch 'feat/add_heartbeat' into 'main'
  Report the last heartbeat from the allegro hand
  See merge request device/allegro_hand!22
* Driver now reports the last heartbeat from the allegro hand
* Merge branch 'feat/auto_servo_on' into 'main'
  Send servo on automatically
  See merge request device/allegro_hand!17
* Throw on unsupported version
  Instead of it being part of the readyness of the hand
* Manage and clear faults
* Forgot to remove this debug log message
* Send servo on automatically
  This behaviour can be switched off at construction
* Merge branch 'fix/mirror_left_hand' into 'main'
  Interface names now match the ones in the urdf
  See merge request device/allegro_hand!16
* Defaulting torque command to zero
* Not using optional in driver hand commands any more
* delete unnecessary packages
* COLCON IGNORE in the packages that are not use for the moment
* delete src folder
* Merge branch 'feat/node_testing' into 'main'
  Add tests for allegro node
  See merge request device/allegro_hand!9
* Fixed typo in class name
* Merge branch 'fix/periodic_read_ack_handling' into 'main'
  Acknowledge periodic read was received in the finger positions frame
  See merge request device/allegro_hand!7
* Acknowledge periodic read was received in the finger positions frame
* Merge branch 'feat/allegro_system' into 'main'
  ROS2 Allegro System
  See merge request device/allegro_hand!3
* Better test for driver configure()
* Tests for allegro_hand_system. Driver now has an interface
* Merge branch 'feat/driver_node' into 'main'
  Driver and simple node for controlling the hand in torque
  See merge request device/allegro_hand!1
* Tests for remaining functions
* Added more checks for frame parsing. More tests too
* Refactoring how to refer to the state and command hand data
* Added driver tests
* Interface for allegro protocol
* Interface for can_socket
  Also, can_socket header is now public
* Finger torque commands
  Torque control validated in the hand
* Added protocol tests
* Finger position commands
* Bit of encapsulation
* Can now request status and information is now requested periodically
* Request servo on/off
* Publish fingers joint positions
* Introducing ready status and fault parsing
* Report servo on/off status
* Protocol header is now visible. Parsing finger position data
* Splitted protocol into header and source file. Request periodic read
* Requesting and processing serial number
* Requesting and processing hand information
* Node now makes use of the driver
* Added can_socket class to manage access to the CAN bus
* Adding allegro_hand_driver skelleton package
* Contributors: Aina Irisarri, Jordan Palacios
