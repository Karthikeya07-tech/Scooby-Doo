# Perro simulation commands

Run every command from the workspace root (`~/perro_v2`). Each terminal needs the
workspace sourced first:

```bash
cd ~/perro_v2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 1. Build

Rebuild after changing any file in `src/perro`, including the sequence and
action `.txt` files in `src/perro/config` (the simulation reads the installed
copies).

```bash
colcon build --packages-select perro
source install/setup.bash
```

## 2. Start Gazebo (terminal 1)

```bash
ros2 launch perro sim.launch.py
```

Headless, with no Gazebo window:

```bash
ros2 launch perro sim.launch.py gz_args:='-r -s -v 1 empty.sdf'
```

To run a second simulation without disturbing the first, give it its own
domain and partition in that terminal (use the same two variables in every
terminal that talks to it):

```bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=perro_test
ros2 launch perro sim.launch.py gz_args:='-r -s -v 1 empty.sdf'
```

Check that the controllers are up:

```bash
ros2 control list_controllers
```

Restart Gazebo (Ctrl+C, launch again) to reset the robot if it falls over.

## 3. Walk with gait_player (terminal 2)

Walks forward until Ctrl+C, with a 1 s cycle:

```bash
ros2 run perro gait_player
```

Choose the motion: `forward`, `backward`, `left`, `right`, `turn_left` or
`turn_right`.

```bash
ros2 run perro gait_player --ros-args -p motion:=backward
ros2 run perro gait_player --ros-args -p motion:=turn_left
```

| Parameter | Default | Meaning |
|---|---|---|
| `motion` | `forward` | which walk to play |
| `sequence_path` | `''` | play this sequence file instead of `motion` |
| `cycle_period` | `1.0` | seconds per walking cycle (bigger = slower) |
| `cycles` | `0` | stop after this many cycles; 0 = walk until Ctrl+C |
| `step_scale` | `1.0` | scale the steps of the file |
| `start_mode` | `ease` | `ease` into row 1, or `fade` in |
| `stance_hip_pitch_ticks` | `0` | stance offset; 0 = old (neutral) stance |
| `stance_knee_ticks` | `0` | stance offset; 0 = old (neutral) stance |
| `record` | `true` | record the run and save plots on exit |
| `plot_dir` | `./gait_plots` | where the plots go |

Examples:

```bash
# Slower walk, stop after 10 cycles
ros2 run perro gait_player --ros-args -p cycle_period:=2.0 -p cycles:=10

# Play your own sequence file
ros2 run perro gait_player --ros-args -p sequence_path:=$HOME/perro/src/perro/config/front_corrected.txt

# Walk from the taller "new" stance
ros2 run perro gait_player --ros-args -p stance_hip_pitch_ticks:=34 -p stance_knee_ticks:=65
```

On exit the run is plotted into `gait_plots/<date>_<time>/`: `trajectory.png`
(actual vs. straight path), `feet.png`, `joints.png`, `summary.txt` (forward,
sideways and yaw per cycle) and `record.npz`.

## 4. Drive with the keyboard (terminals 2 and 3)

Terminal 2, the gait node:

```bash
ros2 run perro teleop_gait
```

Terminal 3, the keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Key | Motion |
|---|---|
| `i` / `,` | forward / backward |
| `J` / `L` (Shift) | sideways left / right |
| `j` / `l` | turn left / right in place |
| `k` | stop in the neutral stance |

A motion keeps looping until another key is pressed.

| Parameter | Default | Meaning |
|---|---|---|
| `cycle_period` | `1.0` | seconds per walking cycle |
| `ease_seconds` | `0.5` | ease time when switching motion |
| `deadband` | `0.01` | ignore smaller `/cmd_vel` values |
| `cmd_timeout` | `0.0` | stop if no command for this long; 0 = off |

```bash
ros2 run perro teleop_gait --ros-args -p cycle_period:=1.5
```

Watch what it is doing:

```bash
ros2 topic echo /perro/teleop_status
```

## 5. Pose actions (terminal 2)

Actions: `stand`, `sit`, `tilt_left`, `tilt_right`, `bow`, `shake`, `beg`, `jump`,
`jump_forward`, `pee`, `sleep`, `shake_off`, `dig`.
Each holds neutral for 2 s, plays once, and ends back in neutral.

```bash
ros2 run perro action_player --ros-args -p action:=sit
ros2 run perro action_player --ros-args -p action:=shake
ros2 run perro action_player --ros-args -p action:=beg
```

| Parameter | Default | Meaning |
|---|---|---|
| `action` | `sit` | which action to play |
| `sequence_path` | `''` | play this action file instead of `action` |
| `speed` | `1.0` | 2.0 = twice as fast, 0.5 = half speed |
| `repeat` | `1` | how many times to play it |
| `plot_dir` | `./gait_plots` | where the plot goes |

```bash
ros2 run perro action_player --ros-args -p action:=bow -p speed:=0.5 -p repeat:=3
```

It prints the body nose-up, roll and height range and saves
`gait_plots/<date>_<time>_<action>/body.png`.

Play every action in a row:

```bash
for a in stand sit tilt_left tilt_right bow shake beg jump jump_forward pee sleep shake_off dig; do
  ros2 run perro action_player --ros-args -p action:=$a
done
```

## 6. Regenerate the action files

The keyframes live in `src/perro/perro/pose_actions.py`. After editing them:

```bash
ros2 run perro make_actions                 # all actions
ros2 run perro make_actions sit beg         # only some
colcon build --packages-select perro
```

This writes `src/perro/config/action_<name>.txt` and reports, for each action,
the IK error, the centre-of-mass margin over the contacts, and the peak servo
speed (AX-12A limit about 1200 ticks/s).

## 7. Export a walking sequence

Writes a walk as a hardware sequence file, centred on the neutral pose:

```bash
ros2 run perro export_gait src/perro/config/front_corrected.txt \
  --sequence src/perro/config/front.txt --step-scale 0.7
colcon build --packages-select perro
```

All six walks at once, with no ROS needed:

```bash
python3 hardware_test/export_sequences.py
colcon build --packages-select perro
```

## 8. Useful checks

```bash
ros2 topic list
ros2 topic echo /joint_states --once
ros2 topic echo /model/perro/odometry --once      # body pose
ros2 topic echo /perro/hardware_ticks             # ticks being sent
```
