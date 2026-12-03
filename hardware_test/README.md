# hardware_test/ — running walks and actions on the robot

No ROS node. Python 3 with `dynamixel_sdk`, `pyserial` and `PyYAML`, and a
U2D2 or Xevelabs USB2AX on the AX-12A bus (protocol 1.0, IDs 1–12, 57142 baud).

Scripts look for motion files at `../src/perro/config/` relative to this
folder (the workspace root is `~/perro_v2`).

```bash
cd ~/perro_v2/hardware_test
pip install -r ../requirements.txt    # once
python3 perro_hw.py check             # find the adapter, ping 1–12, no motion
python3 perro_hw.py play --dry-run    # validate the sequence; no motion
```

**Hold the robot or put it on a stand for the first run of anything.**

## perro_hw.py

| command | what it does |
|---|---|
| `check` | find the adapter, ping servos 1–12, report. No motion |
| `stance old` | ease to the hardware neutral pose and hold |
| `stance new` | ease to the taller sim stance and hold |
| `play` | stance → walk N cycles → stance, hold |
| `run` | ease to neutral, hold 2 s, ease to row 1, then send file rows as-is |
| `relax` | torque off (**the robot will sag or fall**) |

Walks (`--motion` is `forward`, `backward`, `left`, `right`, `turn_left`,
`turn_right`):

```bash
python3 perro_hw.py --motion forward    run --cycle-period 1.0 --cycles 5
python3 perro_hw.py --motion backward   run --cycle-period 1.0 --cycles 5
python3 perro_hw.py --motion left       run --cycle-period 2.0 --cycles 5
python3 perro_hw.py --motion turn_left  run --cycle-period 2.0 --cycles 5
```

Pose actions (always `--cycles 1`). Periods must match `docs/ACTIONS.md`:

```bash
python3 perro_hw.py --sequence ../src/perro/config/action_sit.txt run --cycle-period 7.02 --cycles 1
```

Common options (before the command): `--port /dev/ttyUSB0`, `--baud 57142`,
`--scan-baud`, `--sequence FILE`, `--rate 50`, `-y` (skip the `yes` prompt).

Safety behaviour:

- Every moving command shows a servo table first and refuses to move unless
  all 12 servos answer as AX-12A, without error flags, above 9.0 V and below
  65 °C. It then asks you to type `yes`.
- Motion is ramped from the present positions at ≤ 100 ticks/s.
- `play` refuses cycle periods faster than an AX-12A can follow (~1200
  ticks/s no-load); `--allow-fast` overrides.
- `Ctrl+C` stops sending; torque stays on. Use `relax` to release them.

If `check` finds no adapter: `lsusb` must list `0403:6014` (U2D2) or
`16d0:06a7` (USB2AX). If the device appears and then vanishes, `brltty` may
be claiming it (`sudo apt remove brltty`).

## 3D preview without ROS (view_sequence.py)

Plays any walk or `action_*.txt` on the URDF leg kinematics in a matplotlib
window: no ROS, Gazebo or robot, works on Windows (`python` there, not
`python3`). Needs only `numpy`, `PyYAML` and `matplotlib`.

```bash
python view_sequence.py trot_forward              # any action name
python view_sequence.py forward --cycles 3        # walks: forward, backward, left, right, turn_left, turn_right
python view_sequence.py trot_forward --speed 0.25 # slow motion
python view_sequence.py trot_forward --save trot_forward.mp4   # video file (or .gif)
```

Space plays/pauses, left/right steps a frame, the slider scrubs, the mouse
orbits. The files hold joint ticks only, so the body pose is worked out from
which feet are on the floor (dots mark footprints). There is no physics:
slipping and falling over are not shown.

## Keyboard teleop

```bash
python3 teleop_hw.py                 # starts at slow (2.0 s per cycle)
python3 teleop_hw.py --speed normal
```

| Key | Action |
|---|---|
| `i` / `,` | forward / backward |
| `J` / `L` (Shift) | sideways left / right |
| `j` / `l` | turn left / right in place |
| `k` or space | stop in neutral |
| `1` / `2` / `3` | slow / normal / fast |
| `q` | return to neutral and quit |
| Ctrl+C | stop at once, hold the current pose |

## Regenerating walk files

```bash
python3 export_sequences.py                     # all six walks
python3 export_sequences.py --dry-run           # report only
python3 export_sequences.py turn_left right     # some walks only
```

Writes `../src/perro/config/*_corrected.txt`. Rebuild the ROS package before
Gazebo will pick up the new files.
