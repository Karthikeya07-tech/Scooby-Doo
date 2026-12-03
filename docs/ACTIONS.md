# Perro actions and timing

Every walk and action Perro can do, how long it takes, and the exact command
to run it on the robot and in the simulation.

## How timing works

Each motion is a file of servo positions (rows) in `src/perro/config`. The
player spreads the rows evenly over the **cycle period** you give it, so the
cycle period sets the speed:

- **Walks** loop. The cycle period is the time for one full stride (one
  pass through the 49-row file). Smaller is faster.
- **Actions** play once. They were built for one row every 20 ms, so the
  cycle period must be **rows × 0.02 s**. A shorter period plays the action
  faster than designed and may outrun the servos (AX-12A, about 1200
  ticks/s); a longer one plays it in slow motion.

Hardware commands run from `~/perro_v2/hardware_test`. Simulation commands need
Gazebo running (see [SIMULATION_COMMANDS.md](SIMULATION_COMMANDS.md)).

## Walking

| Motion | File | Cycle period |
|---|---|---|
| Forward | `front_corrected.txt` | **1.0 s** |
| Backward | `back_corrected.txt` | **1.0 s** |
| Sideways left | `l_left_corrected.txt` | **2.0 s** |
| Sideways right | `l_right_corrected.txt` | **2.0 s** |
| Turn left | `t_left_corrected.txt` | **2.0 s** |
| Turn right | `t_right_corrected.txt` | **2.0 s** |

The servos follow every row exactly from about 1.9 s per cycle (2.1 s for
turns). Faster than that, they round off the largest steps; forward and
backward work well at 1.0 s.

Robot (`--cycles` = number of strides):

```bash
python3 perro_hw.py --motion forward    run --cycle-period 1.0 --cycles 5
python3 perro_hw.py --motion backward   run --cycle-period 1.0 --cycles 5
python3 perro_hw.py --motion left       run --cycle-period 2.0 --cycles 5
python3 perro_hw.py --motion right      run --cycle-period 2.0 --cycles 5
python3 perro_hw.py --motion turn_left  run --cycle-period 2.0 --cycles 5
python3 perro_hw.py --motion turn_right run --cycle-period 2.0 --cycles 5
```

Simulation (`cycles:=0` walks until Ctrl+C):

```bash
ros2 run perro gait_player --ros-args -p motion:=forward   -p cycle_period:=1.0
ros2 run perro gait_player --ros-args -p motion:=turn_left -p cycle_period:=2.0
```

Keyboard teleop uses one cycle period for every motion; its speed keys are
`1` = 2.0 s, `2` = 1.0 s, `3` = 0.6 s (robot: `python3 teleop_hw.py`).

## Actions

Every action starts and ends in the neutral stance and plays once.

| Action | What it does | Length | Rows | `--cycle-period` |
|---|---|---|---|---|
| `stand` | Rises 2.5 cm taller, holds 2 s, back down | 4.0 s | 201 | **4.02** |
| `sit` | Back legs fold, front legs straighten: 45° nose-up, holds 3 s | 7.0 s | 351 | **7.02** |
| `tilt_left` | Rolls 15° to the left, holds 2 s | 4.0 s | 201 | **4.02** |
| `tilt_right` | Rolls 15° to the right, holds 2 s | 4.0 s | 201 | **4.02** |
| `bow` | Dips 20° nose-down, holds 2 s | 4.4 s | 221 | **4.42** |
| `shake` | Leans back, lifts the front right paw and shakes hands 3 times | 7.1 s | 354 | **7.08** |
| `beg` | Steps the back feet forward, sits up on its haunches, lifts both front paws for 3 s, gets back up | 35.3 s | 1766 | **35.32** |
| `jump` | Crouches, snaps the legs out at full servo speed and torque, lands in a crouch | 3.3 s | 165 | **3.30** |
| `jump_forward` | Rear-heavy push that lunges the body forward, then swings the feet ahead | 3.2 s | 161 | **3.22** |
| `pee` | Leans, lifts the back right leg for 5 s, then kicks back with both back legs to cover it | 27.1 s | 1354 | **27.08** |
| `sleep` | Steps the feet out, lies down on its legs, sleeps 5 s, gets back up | 28.9 s | 1446 | **28.92** |
| `shake_off` | Twists side to side 12 times, like shaking off water | 3.8 s | 190 | **3.80** |
| `dig` | Bows and scrapes at the ground, 3 strokes per front paw, twice each side | 20.9 s | 1043 | **20.86** |
| `trot_forward` | The trot's diagonal prance (FL+RR, then FR+RL), each pair landing 5 cm ahead; travels about 27.5 cm in 12 steps | 3.8 s | 191 | **3.82** |
| `run` | Dog-like flying trot: crouch, 12 strides at 0.33 s (10 cm stride, 2.5 cm lift, 40% stance with a 2 cm push), ramping in and out | 4.9 s | 243 | **4.86** |
| `run_upright` | `run` without the crouch: the same strides at standing height. A little faster, but the knees nearly straighten in each push, so the servos are flat out more often | 4.1 s | 203 | **4.06** |

`jump` must run at exactly its cycle period: its push sends the end pose in
a single row and then waits for the servos, so stretching or squeezing the
file changes the push. The same goes for `run` and `run_upright`, which need AX-18A on the hip
pitch and knee joints to leave the ground (see `mujoco_sim/README.md`); on
AX-12A it only manages a fast trot with the servos flat out a third of the
time. Hold or tether the robot for the first tries.

Robot (always `--cycles 1`):

```bash
python3 perro_hw.py --sequence ../src/perro/config/action_stand.txt        run --cycle-period 4.02  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_sit.txt          run --cycle-period 7.02  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_tilt_left.txt    run --cycle-period 4.02  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_tilt_right.txt   run --cycle-period 4.02  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_bow.txt          run --cycle-period 4.42  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_shake.txt        run --cycle-period 7.08  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_beg.txt          run --cycle-period 35.32 --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_jump.txt         run --cycle-period 3.30  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_jump_forward.txt run --cycle-period 3.22  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_pee.txt          run --cycle-period 27.08 --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_sleep.txt        run --cycle-period 28.92 --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_shake_off.txt    run --cycle-period 3.80  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_dig.txt          run --cycle-period 20.86 --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_trot_forward.txt run --cycle-period 3.82  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_run.txt          run --cycle-period 4.86  --cycles 1
python3 perro_hw.py --sequence ../src/perro/config/action_run_upright.txt  run --cycle-period 4.06  --cycles 1
```

Simulation (the timing is built in; `speed` scales it):

```bash
ros2 run perro action_player --ros-args -p action:=sit
ros2 run perro action_player --ros-args -p action:=dig -p speed:=0.5   # half speed
```

## After regenerating an action

`make_actions` can change an action's length. Count its rows and multiply
by 0.02 for the new cycle period:

```bash
wc -l < ~/perro_v2/src/perro/config/action_sit.txt    # e.g. 351 rows -> --cycle-period 7.02
```
