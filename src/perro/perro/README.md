# perro/ — Python nodes

Package Python code. After `colcon build` and `source install/setup.bash`,
these run as `ros2 run perro <entry>`.

| File | Role |
|---|---|
| `gait_player.py` | Loop a walk in Gazebo. Holds home 2 s, eases into row 1, then streams ticks as joint commands. Default file: `front_corrected.txt`. |
| `teleop_gait.py` | Same walks, chosen from `/cmd_vel` (use `teleop_twist_keyboard`). |
| `action_player.py` | Play one `action_*.txt` once. Timing is built in (`speed` scales it). |
| `pose_actions.py` | Keyframes → IK every 20 ms → `config/action_*.txt`. Entry: `make_actions`. |
| `kinematics.py` | Leg forward kinematics from the URDF. Used by `pose_actions`. |
| `export_gait.py` | Write one walk file centred on `hardware_home_ticks`. |
| `gait_plots.py` | Save joint/odometry plots when `gait_player` has `record:=true`. |

Walks and actions share the same tick format and the same joint order as the
hardware player. Do not change `JOINT_NAMES` in `gait_player.py` without
updating `hardware_test/perro_hw.py` and `config/servo_map.yaml`.
