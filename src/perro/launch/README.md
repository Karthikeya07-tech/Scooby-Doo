# launch/ — Gazebo

`sim.launch.py` starts Gazebo Harmonic, publishes `robot_description` from
the xacro, spawns the robot at `z=0.20` m, bridges `/clock` and odometry,
and loads `joint_state_broadcaster` plus `forward_position_controller`.

It does **not** start walking. Use `ros2 run perro gait_player` or
`action_player` in another terminal.

```bash
cd ~/perro_v2 && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch perro sim.launch.py
# headless:
ros2 launch perro sim.launch.py gz_args:='-r -s -v 1 empty.sdf'
```

Check controllers: `ros2 control list_controllers`. Restart the launch if
the robot falls over. More commands: `docs/SIMULATION_COMMANDS.md`.
