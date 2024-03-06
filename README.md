Allegro Hand
============

## Packages related

![Allegro hand image](gazebo_screenshot.png)

* allegro_hand_description: Package that contains the URDF and launch files for Gazebo and RViz.
* allegro_hand_controller_configuration: Package that contains the controller configurations for the Allegro hand.


## Simulation

Launch RViz visualization:

```console
ros2 launch allegro_hand_description show.launch.py
```

Read /join_state topic:

```console
ros2 topic echo /joint_states
```

Launch Gazebo simulation:

```console
ros2 launch allegro_hand_description gazebo.launch.py
```

Launch Gazebo with RViz visualization at the same time:

```console
ros2 launch allegro_hand_description gazebo.launch.py rviz_launch:=true
```