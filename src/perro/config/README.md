# config/ — walks, actions, and calibration

These files are installed into the package share. Gazebo reads the **installed**
copies, so rebuild after you change a `.txt` or `.yaml` here:

```bash
cd ~/perro_v2 && colcon build --packages-select perro && source install/setup.bash
```

The robot player (`hardware_test/perro_hw.py`) reads this folder from source,
not from `install/`.

## Servo map and controllers

| File | Role |
|---|---|
| `servo_map.yaml` | joint IDs, tick→radian map, `hardware_home_ticks` (neutral) |
| `controllers.yaml` | `joint_state_broadcaster` + `forward_position_controller` |

Neutral pose (IDs 1–12): `512, 359, 512, 512, 665, 512, 512, 359, 512, 512, 665, 512`.

## Walks (loop)

`*_corrected.txt` is what both Gazebo (`gait_player`) and the robot play.

| Motion | Original MATLAB file | Played file | Period |
|---|---|---|---|
| forward | `front.txt` | `front_corrected.txt` | 1.0 s |
| backward | `back.txt` | `back_corrected.txt` | 1.0 s |
| left | `l_left.txt` | `l_left_corrected.txt` | 2.0 s |
| right | `l_right.txt` | `l_right_corrected.txt` | 2.0 s |
| turn left | `t_left.txt` | `t_left_corrected.txt` | 2.0 s |
| turn right | `t_right.txt` | `t_right_corrected.txt` | 2.0 s |

Regenerate the corrected files from `~/perro_v2/hardware_test`:

```bash
python3 export_sequences.py --dry-run
python3 export_sequences.py
```

Each walk file is 49 rows of Dynamixel sync-write packets (wrapper +
SYNC WRITE + 12 goal positions + checksums). See
`docs/ESP32_P4_FIRMWARE_GUIDE.txt` for the exact byte layout.

## Pose actions (play once)

`action_<name>.txt` — sit, stand, bow, tilt, shake, beg, jump, jump_forward,
pee, sleep, shake_off, dig. Built by `ros2 run perro make_actions`. Timing:
`docs/ACTIONS.md`.
