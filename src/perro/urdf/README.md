# urdf/ — robot model

`perro.urdf.xacro` is the Gazebo / `robot_state_publisher` model: 12 revolute
joints (AX-12A limits), collision/visual meshes, and `ros2_control` with
`gz_ros2_control/GazeboSimSystem`.

Home joint angles in the xacro match the hardware neutral ticks in
`config/servo_map.yaml` (`hardware_home_ticks`). If you change the spawn
stance, keep those two files in sync with `gait_player` defaults.

Meshes are loaded from the `perro` package share (`meshes/`).
