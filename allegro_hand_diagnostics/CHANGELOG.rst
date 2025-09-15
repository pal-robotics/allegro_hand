^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package allegro_hand_diagnostics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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

1.4.2 (2025-03-25)
------------------

1.4.1 (2025-03-17)
------------------

1.4.0 (2025-03-03)
------------------
* Added temperature states to diagnostics
* Contributors: Jordan Palacios

1.3.0 (2025-01-16)
------------------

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
* fix spinning diagnostic node
* Merge branch 'feat/servo_on_recovery' into 'main'
  Check responsiveness and servo on recovery
  See merge request device/allegro_hand!23
* Check for device heartbeat and update the responsiveness status
  When recovering, trigger a new servo on
* Use an alias for the clock and time_point
* Merge branch 'feat/add_diagnostics' into 'main'
  Add diagnostics
  See merge request device/allegro_hand!21
* Produce heartbeat diagnostic
* Diagnostics class now has an interface
* Using constructors based on node intefaces
  This way diagnostics can work with nodes and lifecycle nodes
* Adding allegro_hand_diagnostics package
  Information diagnostics only for now
* Contributors: Aina, Jordan Palacios
