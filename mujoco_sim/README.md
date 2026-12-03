# Physics preview in MuJoCo (no ROS)

Plays any Perro motion file on the URDF in MuJoCo with a model of the
Dynamixel servos, so you can see whether the hardware can actually do it:
speed, air time, tipping, and how often the servos run flat out.

```bash
pip install mujoco pillow imageio imageio-ffmpeg
cd mujoco_sim
python simulate.py run --servo ax18a_legs                       # numbers only
python simulate.py run --compare ax12a ax18a_legs mx28 --video ../videos/run_compare.mp4
python simulate.py run --servo ax18a_legs --slowdown 4 --video ../videos/run_slow.mp4
python simulate.py run run_upright --servo ax18a_legs --video ../videos/run_vs_upright.mp4
python simulate.py trot_forward --servo ax12a
python simulate.py forward --cycles 3                           # walks too
```

Servo fits (`--servo` / `--compare`):

| Fit | Joints |
|---|---|
| `ax12a` | AX-12A everywhere (1.5 N·m, 59 rpm) |
| `ax18a` | AX-18A everywhere (1.8 N·m, 97 rpm) |
| `ax18a_legs` | AX-12A on hip roll, AX-18A on hip pitch and knee |
| `mx28` | MX-28 at 12 V (2.5 N·m, 55 rpm, 72 g) |
| `mx28_14v` | MX-28 at 14.8 V (3.1 N·m, 67 rpm) |

Each servo is modelled as a position servo whose torque falls off linearly
with speed (stall torque at rest, zero at no-load speed), with full torque at
32 ticks of error for AX and 2 degrees for MX, plus estimated rotor inertia
and gear friction. Link masses are adjusted for the heavier MX-28.

`run` results (4.86 s action, flat floor, friction 1.2):

| Fit | Distance | Best speed | Airborne | Servos flat out |
|---|---|---|---|---|
| `ax12a` | 86 cm | 28 cm/s | 13% (fast trot) | 33% |
| `ax18a_legs` | 157 cm | 52 cm/s | 20% (flying trot) | 22% |
| `mx28` | 92 cm | 32 cm/s | 6% | 41% |

`run_upright` (no crouch, 4.06 s) on `ax18a_legs`: 166 cm, 56 cm/s, 14%
airborne, servos flat out 32%. Body roll is about 4 degrees RMS (10 degrees
peak) in both runs; it comes from the diagonal trot rocking onto one pair of
feet, not from the crouch.

Limits: the playback is open loop (no feedback), the inertia and gain values
are estimates, and backlash, battery sag, heat and the bus current limit are
not modelled. Use it to compare options, not as a promise of exact speed.
