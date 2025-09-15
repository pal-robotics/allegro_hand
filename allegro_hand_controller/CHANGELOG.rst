^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_controller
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
* Fixing pipelines
* Fixing subscriber
* Fixing test in order to use robot description
* rm unused files
* Fixing pipeline for simulation
* Fix pipeline
* rm unused file
* Fix clamping torque
* Formatting fixes tests
* Formatting fixes
* Refactor allegro controller
* Fix cartesian to take ee prefix name
* Addinc compute parameters
* Finish simulation controller
* Adding cartesian control in simulation
* Adding side to topic for subscription
* Fixing order fingers
* fix header parameters
* Remove unused variables
* Adding release of interfaces
* Adding interpolation
* Fixing trajectory
* Adding trajectory for fingertip
* Fixing trajectory
* Fix config cartesian
* Add specific name for controller
* Adding grasping demo joint
* Grasping demo
* Tuning gain
* Fix controller
* Adding interactive marker + Cartesian controller
* Add cartesian controller tmp
* Fix update rate frquency
* Adding temporary trajectory generation
* Limiting joint position
* Contributors: Aina, ileniaperrella, vivianamorlando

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
* Fix deprecated generate_parameter_library header
* Contributors: Noel Jimenez

1.4.0 (2025-03-03)
------------------
* Fix hardware_interface deprecation warnings
* Release assigned interfaces for test
* Add side on the publisher and msg
* Add side on topic for the controller
* Contributors: Aina, Noel Jimenez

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
* Merge branch 'fix/wrong_versions' into 'main'
  Fixed version of latest added packages
  See merge request device/allegro_hand!33
* Fixed version of latest added packages
* Merge branch 'feat/bhand_controller' into 'main'
  bhand controller
  See merge request device/allegro_hand!19
* change definition of bhand\_ type
* use std pointers instead of raw pointers for BHand
* rename current position, desired position and torque variables
* apply changes from variables definition
* change to proper definition of variables
* remove i_clamp as it's no used
* include the initController function into the on_config and on_active
* delete unnecessary parameters
* add trajectory demo
* adapt init test for rolling
* add libhand for controller
* remove xela dependency from the controller
* fix joint callback last '}'
  linters
* create plugin for allegro controller
* update allegro hand parameters need
* create a callback for topic msg to be able to send desired positions
* update function for controller
* update controller with callback for setting desire position
* Update test with alll 16 joints set up
* Add test of controller
* init functino for bhand lib
* review with vmo about on_controller function
* update params fucntion
* update from scratch
* correct yaml parameter name
* add on_configre on_active and on_deactive functions
* state and command interface
* install library with generate param
* add dependencies
* correct definition of on_init and update functions
* on init function
* auto generate params
* add library and basic package for the controller
* Contributors: Aina, Aina Irisarri, Jordan Palacios
