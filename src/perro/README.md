# src/perro/ — ROS 2 package

`ament_python` package named `perro`. It installs the URDF, meshes, launch
file, walk/action files, and the Python nodes.

| Path | Role |
|---|---|
| `package.xml`, `setup.py`, `setup.cfg` | package metadata and entry points |
| `config/` | servo map, ros2_control, walk files, pose actions |
| `launch/sim.launch.py` | Gazebo + spawn + controllers |
| `urdf/perro.urdf.xacro` | robot model |
| `meshes/` | STL parts referenced by the URDF |
| `perro/` | Python nodes (gait, teleop, actions, IK) |
| `test/` | pytest checks for the walk files |
| `resource/perro` | ament index marker |

## Entry points (`ros2 run perro …`)

| Command | Module | What it does |
|---|---|---|
| `gait_player` | `perro.gait_player` | loop a walk in Gazebo |
| `teleop_gait` | `perro.teleop_gait` | walk from `/cmd_vel` |
| `action_player` | `perro.action_player` | play one pose action |
| `make_actions` | `perro.pose_actions` | regenerate `action_*.txt` from keyframes |
| `export_gait` | `perro.export_gait` | write a walk file centred on hardware home |

Gazebo launch does **not** start a gait. Start walking in a second terminal.

```bash
ros2 launch perro sim.launch.py
ros2 run perro gait_player --ros-args -p motion:=forward -p cycles:=5
```
