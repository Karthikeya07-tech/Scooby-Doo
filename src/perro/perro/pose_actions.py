"""
Generate Perro pose actions (sit, tilt, bow, shake hands, ...) as tick files.

Each action is a list of keyframes giving the body pose (shift in cm, roll /
nose-up / yaw in degrees) and, where needed, foot targets. Feet stay planted
in the world unless a keyframe moves them. Every 20 ms sample is solved with
inverse kinematics on the URDF and written as hardware ticks in the
front.txt format, so the same file plays in simulation (action_player) and
on the robot (hardware_test/perro_hw.py run). Every action starts and ends
in the neutral pose.

  ros2 run perro make_actions [ACTION ...] [--output-dir src/perro/config]
"""

import argparse
import math
import os
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from perro.gait_player import (
    _format_front_row,
    GaitPlayer,
    HOME_HIP_PITCH_OFFSETS,
    HOME_KNEE_OFFSETS,
    JOINT_NAMES,
)
from perro.kinematics import LegKinematics, LEGS
from scipy.optimize import least_squares
import yaml


ROW_PERIOD = 0.02  # seconds between rows in an action file
AX12A_MAX_TICKS_PER_SECOND = 1200
# Keyframes with seconds=None run as fast as the servos turn: the busiest
# joint moves at this speed the whole way, with no ease in or out.
MAX_SPEED_TICKS_PER_SECOND = 1100
MAX_SPEED_SAMPLES = 200  # path samples used to time a max-speed keyframe
# Keyframes with seconds=0 snap: the target is sent in one row, so each servo
# sees the whole move as its error and turns at full speed and full torque
# (an AX-12A's torque grows with its error, so a ramped goal it keeps up with
# pushes weakly). The target is then held while the servos get there,
# estimated at SNAP_TICKS_PER_SECOND (below the no-load top speed, as the
# servos are loaded).
SNAP_TICKS_PER_SECOND = 1000
FOOT_RADIUS = 0.006  # m, the foot-tip collision sphere
# Rear corners of the flat base plate (base_link frame, m).
BASE_REAR_CORNERS = (np.array([-0.1, 0.04, 0.0]), np.array([-0.1, -0.04, 0.0]))
CONTACT_TOLERANCE = 0.005  # m; mesh points this close to the floor carry load


def _rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _pose(x=0.0, y=0.0, z=0.0, roll=0.0, nose_up=0.0, yaw=0.0, feet=None):
    """
    Body pose relative to neutral.

    x/y/z in cm (forward, left, up), roll in degrees (+ = right side down),
    nose_up in degrees, yaw in degrees (+ = left). feet maps a leg to
    ('world', (dx, dy, dz)): cm from its neutral spot on the ground (dz > 0
    lifts it), or ('body', (x, y, z)): cm in the body frame (a raised paw).
    """
    return {'xyz': np.array([x, y, z]) / 100.0,
            'rpy': np.radians([roll, -nose_up, yaw]),
            'feet': dict(feet or {})}


NEUTRAL = _pose()


def _planted(dx=0.0, dy=0.0):
    return ('world', (dx, dy, 0.0))


def _lifted(dx=0.0, dy=0.0, height=3.0):
    return ('world', (dx, dy, height))


def _hold(target, seconds=2.0, ease=1.0):
    return [(ease, target), (seconds, target), (ease, NEUTRAL)]


# Shake hands: lean back and to the left so FL, RL and RR carry the robot,
# then lift the front right paw and shake it.
SHAKE_LEAN = {'x': -3.0, 'y': 2.5, 'z': -1.5, 'nose_up': 8.0, 'roll': -4.0}
PAW_UP = ('body', (18.0, -11.0, 1.0))
PAW_DOWN = ('body', (18.0, -11.0, -2.5))


def _shake():
    lean = _pose(**SHAKE_LEAN)
    frames = [(1.2, lean), (0.5, lean),
              (0.8, _pose(**SHAKE_LEAN, feet={'FR': PAW_UP}))]
    for _ in range(3):
        frames += [(0.35, _pose(**SHAKE_LEAN, feet={'FR': PAW_DOWN})),
                   (0.35, _pose(**SHAKE_LEAN, feet={'FR': PAW_UP}))]
    frames += [(0.8, lean), (0.4, lean), (1.2, NEUTRAL)]
    return frames


# Sitting: the body pitches nose-up with the rear edge of the base plate
# about BUTT_X (cm, world, from the neutral body centre) and is lowered until
# the base or shins rest on the floor (see PoseSolver.seat).
BUTT_X = -1.0
BUTT_PRESS = 0.3  # cm the lowest point is pushed into the floor to load it
# Sitting up like a human: standing, the rear feet step REAR_STEP cm forward
# under the body, the robot sits on its hocks behind them, tips back to
# UPRIGHT_NOSE_UP and lifts both paws. The centre of mass then sits between
# the hocks and the rear feet.
# Balance with the paws up is judged at the pose the robot really settles
# into: the commanded joint angles with the body tipped until the rear feet
# and the rear end both rest on the floor. Pressing the seated poses into the
# floor (BEG_PRESS) makes it pivot forward over the rear feet, so the old
# 2 cm press settled 12 deg flatter than commanded with the centre of mass
# only 1.1 cm behind the rear feet, and the real robot fell forward when the
# paws came up. Now the paws are tucked in (PAWS) and the press is light, so
# it settles at about 48 deg with the centre of mass 3.0 cm behind the rear
# feet and 5.2 cm in front of the rear contact. (A longer rear step would
# help more, but the RL step then has no balance margin left; a lighter
# press lets the rear end lift between the seated poses.)
REAR_STEP = 14.0
BEG_BUTT_X = -6.0
UPRIGHT_NOSE_UP = 50.0
BEG_PRESS = 1.0  # cm the seated poses are commanded into the floor
# Lowering the chest to get up again needs the rear end held down firmly, or
# the front legs push the robot over backwards.
FEET_DOWN_PRESS = 2.0
# Body shift (cm) while each rear foot steps, away from the lifted foot.
# Once RR is forward, the support triangle for stepping RL is smaller.
STEP_LEAN = {
    'RR': {'x': 3.0, 'y': 3.0, 'z': -1.0},
    'RL': {'x': 5.0, 'y': -4.0, 'z': -2.0},
}
# Begging paws tucked in front of the chest (raising them overhead moves
# the centre of mass back far enough to tip the robot over; holding them far
# out moves it forward).
PAWS = {'FL': ('body', (12.0, 9.7, -9.0)), 'FR': ('body', (12.0, -9.7, -9.0))}
PAWS_SWING = {'FL': ('body', (12.0, 9.7, -12.0)), 'FR': ('body', (12.0, -9.7, -12.0))}


def _seated(ground, nose_up, feet=None, butt_x=None, press=BUTT_PRESS):
    """Sitting pose; PoseSolver.seat lowers it onto whatever touches first."""
    corner = _rotation(np.radians([0.0, -nose_up, 0.0])) @ BASE_REAR_CORNERS[0]
    pose = _pose(x=(BUTT_X if butt_x is None else butt_x) - 100.0 * corner[0],
                 z=100.0 * (ground - corner[2]) - press,
                 nose_up=nose_up, feet=feet)
    pose['seat'] = press
    return pose


def _beg(ground):
    frames = []
    feet = {}
    for leg in ('RR', 'RL'):
        lean = STEP_LEAN[leg]
        frames += [(1.0, _pose(**lean, feet=feet)), (0.3, _pose(**lean, feet=feet)),
                   (0.6, _pose(**lean, feet={
                       **feet, leg: _lifted(REAR_STEP / 2.0, height=3.0)})),
                   (0.6, _pose(**lean, feet={**feet, leg: _planted(REAR_STEP)}))]
        feet[leg] = _planted(REAR_STEP)
    tucked = _pose(x=3.0, z=-1.0, feet=feet)
    crouch = _pose(x=5.0, z=-3.0, nose_up=-5.0, feet=feet)
    feet_down = _seated(ground, 12.0, feet, BEG_BUTT_X, FEET_DOWN_PRESS)
    sit = _seated(ground, 30.0, feet, BEG_BUTT_X, BEG_PRESS)
    sit_up = _seated(ground, UPRIGHT_NOSE_UP, feet, BEG_BUTT_X, BEG_PRESS)
    swing = _seated(ground, UPRIGHT_NOSE_UP, {**feet, **PAWS_SWING}, BEG_BUTT_X, BEG_PRESS)
    paws_up = _seated(ground, UPRIGHT_NOSE_UP, {**feet, **PAWS}, BEG_BUTT_X, BEG_PRESS)
    frames += [(1.0, tucked), (0.3, tucked), (2.0, sit), (0.5, sit),
               (3.0, sit_up), (0.5, sit_up), (1.6, swing), (1.0, paws_up),
               (3.0, paws_up), (1.0, swing), (1.6, sit_up), (0.5, sit_up),
               (2.0, sit), (0.5, sit),
               # Lower the chest until the rear feet are back on the floor
               # and lean forward over the front feet before rising, or the
               # front legs push the robot over backwards.
               (1.5, feet_down), (0.5, feet_down),
               (2.0, crouch), (0.5, crouch), (1.0, tucked), (0.3, tucked)]
    for leg in ('RL', 'RR'):
        lean = STEP_LEAN[leg]
        frames += [(1.0, _pose(**lean, feet=feet)), (0.3, _pose(**lean, feet=feet)),
                   (0.6, _pose(**lean, feet={
                       **feet, leg: _lifted(REAR_STEP / 2.0, height=3.0)})),
                   (0.6, _pose(**lean, feet={**feet, leg: _planted()}))]
        feet.pop(leg)
    frames += [(1.0, NEUTRAL)]
    return frames


# Jump: crouch deep, then snap all four legs out (full servo speed and
# torque) and stop while the body is still moving fast so it carries on
# upwards, snap the feet up in the air, then land into a crouch to soak up the
# impact. The servos lift the body fastest (about 40 cm/s) with the legs well
# bent; near straight legs each tick lifts it far less, so the push ends early.
JUMP_CROUCH = -6.0  # cm from the neutral body height
JUMP_PUSH = -1.0
JUMP_TUCK = -3.5    # legs this short in the air
JUMP_LAND = -3.5


def _jump():
    crouch = _pose(z=JUMP_CROUCH)
    land = _pose(z=JUMP_LAND)
    return [(1.0, crouch), (0.4, crouch), (0, _pose(z=JUMP_PUSH)),
            (0, _pose(z=JUMP_TUCK)), (0.3, land), (0.3, land), (1.0, NEUTRAL)]


# Forward jump: crouch with the rear end lower, so the rear legs have the
# longer stroke, then push at full servo speed with the body moving forward
# and pitching nose-down: the rear legs drive harder than the front ones.
# The feet then swing forward and land JUMP_FORWARD cm ahead; standing there
# is the neutral pose again.
JUMP_FORWARD = 4.0  # cm
FORWARD_CROUCH = {'x': -2.0, 'z': -4.0, 'nose_up': 6.0}
FORWARD_PUSH = {'x': 3.0, 'z': -1.0, 'nose_up': -6.0}


def _jump_forward():
    crouch = _pose(**FORWARD_CROUCH)
    airborne = _pose(x=JUMP_FORWARD, z=-1.0, feet={
        leg: _lifted(JUMP_FORWARD, height=2.0) for leg in LEGS})
    landed = {leg: _planted(JUMP_FORWARD) for leg in LEGS}
    land = _pose(x=JUMP_FORWARD, z=JUMP_LAND, feet=landed)
    return [(1.0, crouch), (0.4, crouch), (None, _pose(**FORWARD_PUSH)),
            (None, airborne), (None, _pose(x=JUMP_FORWARD, z=JUMP_TUCK, feet=landed)),
            (0.3, land), (1.0, _pose(x=JUMP_FORWARD, feet=landed))]


# Scraping one foot (digging, kicking sand): it stays SCRAPE_HEIGHT cm up
# while dragged so it is not counted as a support foot.
SCRAPE_LIFT = 2.5    # cm
SCRAPE_HEIGHT = 0.8  # cm


def _scrapes(leg, lean, reach, pull, strokes, pace=1.0):
    """Lean, scrape leg from reach to pull (cm from its spot) strokes times, plant it.

    pace stretches each stroke (rear knees turn further per cm than front ones).
    """
    frames = [(0.8, _pose(**lean)), (0.2, _pose(**lean))]
    for _ in range(strokes):
        for seconds, foot in ((0.3, (reach, 0.0, SCRAPE_LIFT)),
                              (0.15, (reach, 0.0, SCRAPE_HEIGHT)),
                              (0.3, (pull, 0.0, SCRAPE_HEIGHT)),
                              (0.15, (pull, 0.0, SCRAPE_LIFT))):
            frames.append((seconds * pace, _pose(**lean, feet={leg: ('world', foot)})))
    return frames + [(0.3, _pose(**lean, feet={leg: ('world', (0.0, 0.0, SCRAPE_LIFT))})),
                     (0.3, _pose(**lean))]


# Pee: lean forward and left onto FL, FR and RL, then lift the rear right leg
# out to the side and hold it for PEE_SECONDS. Then cover it up: lean forward
# and away from each rear leg in turn and kick it back, scraping the floor.
PEE_LEAN = {'x': 4.0, 'y': 3.5, 'z': -1.5, 'roll': -5.0}
PEE_LEG = ('body', (-13.0, -16.0, -5.0))
PEE_SECONDS = 5.0
KICK_LEAN = {'x': 3.0, 'y': 3.0, 'z': -1.0, 'roll': 4.0}  # away from the kicking leg
KICK_REACH = 5.0   # cm in front of the rear foot's neutral spot (the body is 3 cm forward)
KICK_PULL = -2.0   # cm behind it
KICK_STROKES = 2
KICK_ROUNDS = 2
KICK_PACE = 1.5    # strokes this much slower than digging, for the AX-12A


def _pee():
    lean = _pose(**PEE_LEAN)
    lifted = _pose(**PEE_LEAN, feet={'RR': PEE_LEG})
    frames = [(1.2, lean), (0.4, lean), (1.0, lifted), (PEE_SECONDS, lifted),
              (1.0, lean), (0.3, lean)]
    for _ in range(KICK_ROUNDS):
        for leg in ('RL', 'RR'):
            side = -1.0 if leg == 'RL' else 1.0  # lean away from the leg
            kick_lean = {**KICK_LEAN, 'y': side * KICK_LEAN['y'],
                         'roll': -side * KICK_LEAN['roll']}
            frames += _scrapes(leg, kick_lean, KICK_REACH, KICK_PULL, KICK_STROKES,
                               KICK_PACE)
    return frames + [(1.2, NEUTRAL)]


# Sleep: crouch, step each foot out (front feet forward, rear feet back), then
# lower the body straight down until the legs lie nearly flat (a "sploot")
# and it rests on the shins about 4 cm above the floor; hold SLEEP_SECONDS
# and get up the same way. The feet are stepped, not slid: with the weight on
# them the servos cannot drag them back in against the floor friction.
SLEEP_SLIDE = 5.0      # cm each foot steps out; at 6.5 a rear leg flips to another IK branch
SLEEP_STEP_Z = -4.5    # cm; body height while stepping
# cm the body leans away from the lifted foot, mostly sideways: with the feet
# spread fore and aft the diagonal the robot balances on runs lengthwise.
SLEEP_STEP_LEAN = {'x': 1.0, 'y': 3.5}
SLEEP_SECONDS = 5.0


def _sleep_steps(feet, order, out):
    """Step each leg in order out (or back in), leaning away from it."""
    frames = []
    for leg in order:
        lean = {'x': -SLEEP_STEP_LEAN['x'] if leg[0] == 'F' else SLEEP_STEP_LEAN['x'],
                'y': -SLEEP_STEP_LEAN['y'] if leg[1] == 'L' else SLEEP_STEP_LEAN['y'],
                'z': SLEEP_STEP_Z}
        target = (SLEEP_SLIDE if leg[0] == 'F' else -SLEEP_SLIDE) if out else 0.0
        middle = (feet[leg][1][0] + target) / 2.0
        frames += [(0.8, _pose(**lean, feet=feet)), (0.2, _pose(**lean, feet=feet)),
                   (0.4, _pose(**lean, feet={**feet, leg: _lifted(middle, height=2.0)})),
                   (0.4, _pose(**lean, feet={**feet, leg: _planted(target)}))]
        feet[leg] = _planted(target)
    return frames


def _sleep(ground):
    feet = {leg: _planted() for leg in LEGS}
    frames = [(1.5, _pose(z=SLEEP_STEP_Z)), (0.3, _pose(z=SLEEP_STEP_Z))]
    frames += _sleep_steps(feet, ('FL', 'RR', 'FR', 'RL'), out=True)
    spread = _pose(z=SLEEP_STEP_Z, feet=feet)
    lying = _seated(ground, 0.0, dict(feet), butt_x=-10.0)
    frames += [(0.8, spread), (0.3, spread), (2.0, lying), (SLEEP_SECONDS, lying),
               (2.0, spread), (0.3, spread)]
    frames += _sleep_steps(feet, ('RL', 'FR', 'RR', 'FL'), out=False)
    frames += [(0.8, _pose(z=SLEEP_STEP_Z)), (1.5, NEUTRAL)]
    return frames


# Sit: a bow the other way round. All four feet stay planted, the rear legs
# fold and the front legs straighten, tipping the body nose-up until the rear
# end is just above the floor (steeper poses push the rear legs into it).
SIT = {'x': 3.0, 'z': -3.0, 'nose_up': 45.0}


# Shake off water: feet planted, the body twists quickly from side to side
# (roll with a little yaw and sideways sway), building up and then dying away.
SHAKE_OFF_ROLL = 11.0     # degrees at full swing (bigger is past AX-12A speed)
SHAKE_OFF_YAW = 5.0       # degrees at full swing
SHAKE_OFF_SWAY = 1.0      # cm sideways at full swing
SHAKE_OFF_HALF = 0.16     # seconds per swing to one side
SHAKE_OFF_SWINGS = (0.4, 0.7, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.7, 0.4)


def _shake_off():
    ready = _pose(z=-1.0)
    frames = [(0.6, ready), (0.2, ready)]
    for i, size in enumerate(SHAKE_OFF_SWINGS):
        side = 1.0 if i % 2 == 0 else -1.0
        frames.append((SHAKE_OFF_HALF, _pose(
            y=-side * size * SHAKE_OFF_SWAY, z=-1.0, roll=side * size * SHAKE_OFF_ROLL,
            yaw=side * size * SHAKE_OFF_YAW)))
    return frames + [(SHAKE_OFF_HALF, ready), (0.3, ready), (0.6, NEUTRAL)]


# Dig: bow, lean back and away from one front paw so the other three feet
# hold the robot, then scrape that paw: reach forward, drop to just above the
# floor, drag it back, lift; a few strokes, put it down, lean the other way
# and dig with the other paw.
DIG_BOW = {'x': -3.0, 'z': -1.5, 'nose_up': -12.0}
DIG_LEAN = {'y': 2.5, 'roll': 4.0}  # away from the digging paw
DIG_REACH = 2.0    # cm in front of the paw's neutral spot (the body is 3 cm back)
DIG_PULL = -5.0    # cm behind it
DIG_STROKES = 3
DIG_ROUNDS = 2


def _dig():
    bow = _pose(**DIG_BOW)
    frames = [(1.0, bow), (0.3, bow)]
    for _ in range(DIG_ROUNDS):
        for paw in ('FL', 'FR'):
            side = -1.0 if paw == 'FL' else 1.0  # lean away from the paw
            lean = {**DIG_BOW, 'y': side * DIG_LEAN['y'], 'roll': -side * DIG_LEAN['roll']}
            frames += _scrapes(paw, lean, DIG_REACH, DIG_PULL, DIG_STROKES)
    return frames + [(0.8, bow), (0.3, bow), (1.0, NEUTRAL)]


# Dog gaits. There is no spine and no head joint, so the dog is the body
# pitch plus which paws leave the ground. March is a fast four-beat walk in
# place, one paw lifted high, weight leaned onto the other three, in the
# order a dog walks (hind, then the front paw on that side). Trot is a
# quicker diagonal prance: FL with RR, then FR with RL, paws flicked
# forward, and a small rock. Two feet on the floor is the shape
# of the gait, not a pose it can hold.
# Sniff drops the nose and reaches both front paws forward, then brings
# them back.
MARCH_ORDER = ('RL', 'FL', 'RR', 'FR')
MARCH_LIFT = 6.5  # cm
TROT_PAIRS = (('FL', 'RR'), ('FR', 'RL'))
TROT_LIFT = 4.5   # cm
TROT_REACH = 1.5  # cm the airborne paws swing forward
# Trot forward: the same diagonal prance, but each airborne pair lands
# TROT_STRIDE cm ahead of where it took off and the body follows, so it stays
# centred over the four feet. The first and last steps are half a stride so
# it starts and stops square.
TROT_STRIDE = 5.0  # cm
TROT_STEPS = 12    # diagonal steps (6 per pair)
# Run: a flying trot. Diagonal pairs as in the trot, but each paw is down for
# less than half the stride (RUN_DUTY) and the leg pushes RUN_PUSH cm longer
# mid-stance, so the body is thrown up and both pairs are briefly in the air.
# Feet follow the stride in the body frame (a treadmill); the distance comes
# from the feet pushing on the floor. Speed ramps up over RUN_RAMP strides
# and down again.
RUN_PERIOD = 0.33   # s per stride (both pairs)
RUN_DUTY = 0.40     # fraction of the stride each paw is down
RUN_STRIDE = 10.0   # cm the paw sweeps back under the body while down
RUN_LIFT = 2.5      # cm
RUN_PUSH = 2.0      # cm
RUN_CROUCH = -1.5   # cm body height, for a longer push stroke
RUN_STRIDES = 12
RUN_RAMP = 2


def _away(leg, z=-0.8):
    """Lean onto the feet opposite a lifted left or right paw."""
    left = leg[1] == 'L'
    front = leg[0] == 'F'
    return {
        'x': -1.4 if front else 1.4,
        'y': -2.4 if left else 2.4,
        'roll': 5.0 if left else -5.0,
        'z': z,
    }


def _march():
    # Weight moves onto the standing feet before the paw rises. The lift
    # time is the fastest an AX-12A can make this step.
    frames = [(0.3, _pose(z=-0.8))]
    for _ in range(2):
        for leg in MARCH_ORDER:
            lean = _away(leg)
            frames.append((0.2, _pose(**lean)))
            frames.append((0.46, _pose(**lean, feet={leg: _lifted(height=MARCH_LIFT)})))
            frames.append((0.28, _pose(**lean)))
    frames.append((0.4, NEUTRAL))
    return frames


def _trot():
    # 0.29 s per diagonal, against 0.34 s in the first trot. The airborne
    # paws swing forward, and the body rocks onto the stance diagonal.
    frames = [(0.18, _pose(z=-0.2))]
    for _ in range(6):
        for pair in TROT_PAIRS:
            sign = 1.0 if pair[0] == 'FL' else -1.0
            lifted = {leg: _lifted(TROT_REACH, height=TROT_LIFT) for leg in pair}
            frames.append((0.17, _pose(z=0.8, roll=sign * 1.5, feet=lifted)))
            frames.append((0.12, _pose(z=-0.2)))
    frames.append((0.26, NEUTRAL))
    return frames


def _trot_forward():
    # Trot timing and rock, with the feet tracked in the world: the airborne
    # pair swings to its landing spot at the top of the step and drops onto
    # it, and the body moves to the middle of the four feet.
    spots = {leg: 0.0 for leg in LEGS}
    frames = [(0.18, _pose(z=-0.2))]
    for step in range(TROT_STEPS):
        pair = TROT_PAIRS[step % 2]
        stride = TROT_STRIDE / 2.0 if step in (0, TROT_STEPS - 1) else TROT_STRIDE
        start_x = sum(spots.values()) / 4.0
        for leg in pair:
            spots[leg] += stride
        end_x = sum(spots.values()) / 4.0
        sign = 1.0 if pair[0] == 'FL' else -1.0
        feet = {leg: _planted(x) for leg, x in spots.items()}
        lifted = dict(feet, **{leg: _lifted(spots[leg], height=TROT_LIFT) for leg in pair})
        frames.append((0.17, _pose(x=start_x + 0.6 * (end_x - start_x), z=0.8,
                                   roll=sign * 1.5, feet=lifted)))
        frames.append((0.12, _pose(x=end_x, z=-0.2, feet=feet)))
    frames.append((0.26, _pose(x=spots['FL'], feet=feet)))
    return frames


def _run_foot(phase, duty, stride, lift, push):
    """Foot (dx, dz) cm from its neutral spot at a stride phase in [0, 1)."""
    if phase < duty:
        s = phase / duty
        return stride * (0.5 - s), -push * math.sin(math.pi * s)
    s = (phase - duty) / (1.0 - duty)
    smooth = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
    return stride * (smooth - 0.5), lift * math.sin(math.pi * s)


def _run(period=RUN_PERIOD, duty=RUN_DUTY, stride=RUN_STRIDE, lift=RUN_LIFT,
         push=RUN_PUSH, crouch=RUN_CROUCH, strides=RUN_STRIDES, ramp=RUN_RAMP):
    # With crouch 0 the strides start and end at standing height.
    rows = round(period / ROW_PERIOD)
    crouched = _pose(z=crouch)
    frames = [(0.4, crouched), (0.1, crouched)] if crouch else []
    offsets = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}
    total = strides * rows
    for row in range(1, total + 1):
        time = row / rows
        size = min(1.0, time / ramp, (strides - time) / ramp)
        feet = {}
        for leg, offset in offsets.items():
            dx, dz = _run_foot((time + offset) % 1.0, duty, size * stride,
                               size * lift, size * push)
            feet[leg] = ('world', (dx, 0.0, dz))
        frames.append((ROW_PERIOD, _pose(z=crouch, feet=feet)))
    if crouch:
        return frames + [(0.1, crouched), (0.4, NEUTRAL)]
    return frames + [(0.2, NEUTRAL)]


def _sniff():
    low = {'x': -2.0, 'z': -1.0, 'nose_up': -14.0}
    reached = {'FL': _planted(4.0), 'FR': _planted(4.0)}
    frames = [(0.7, _pose(**low)), (0.3, _pose(**low)),
              (0.35, _pose(**low, feet={'FL': _lifted(4.0, height=2.5)})),
              (0.25, _pose(**low, feet={'FL': _planted(4.0)})),
              (0.35, _pose(**low, feet={'FL': _planted(4.0),
                                        'FR': _lifted(4.0, height=2.5)})),
              (0.25, _pose(**low, feet=reached)),
              (1.0, _pose(**low, feet=reached)),
              (0.35, _pose(**low, feet={'FL': _lifted(2.0, height=2.5),
                                        'FR': _planted(4.0)})),
              (0.25, _pose(**low, feet={'FR': _planted(4.0)})),
              (0.35, _pose(**low, feet={'FR': _lifted(2.0, height=2.5)})),
              (0.25, _pose(**low)),
              (0.6, NEUTRAL)]
    return frames


def actions(ground):
    """Return {name: keyframes}; ground is the floor height in base_link (m)."""
    return {
        'stand': _hold(_pose(z=2.5)),
        'sit': _hold(_pose(**SIT), seconds=3.0, ease=2.0),
        'tilt_left': _hold(_pose(roll=-15.0)),
        'tilt_right': _hold(_pose(roll=15.0)),
        'bow': _hold(_pose(x=1.0, z=-1.0, nose_up=-20.0), ease=1.2),
        'shake': _shake(),
        'beg': _beg(ground),
        'jump': _jump(),
        'jump_forward': _jump_forward(),
        'pee': _pee(),
        'sleep': _sleep(ground),
        'shake_off': _shake_off(),
        'dig': _dig(),
        'march': _march(),
        'trot': _trot(),
        'trot_forward': _trot_forward(),
        'run': _run(),
        'run_upright': _run(crouch=0.0),
        'sniff': _sniff(),
    }


ACTION_NAMES = ('stand', 'sit', 'tilt_left', 'tilt_right', 'bow', 'shake', 'beg', 'jump',
                'jump_forward', 'pee', 'sleep', 'shake_off', 'dig', 'march', 'trot',
                'trot_forward', 'run', 'run_upright', 'sniff')


class PoseSolver:
    """Turn body/foot poses into joint angles and hardware ticks."""

    def __init__(self, package_share):
        config = os.path.join(package_share, 'config')
        model = os.path.join(package_share, 'urdf', 'perro.urdf.xacro')
        with open(os.path.join(config, 'servo_map.yaml'), encoding='utf-8') as f:
            servo_map = yaml.safe_load(f)
        entries = sorted(servo_map['joints'].items(), key=lambda e: e[1]['id'])
        self.neutral_ticks = list(servo_map['hardware_home_ticks'])
        self.rad_per_unit = servo_map['rad_per_unit']
        self.directions = [entry['direction'] for _, entry in entries]
        self.home = [
            entry['default_rad'] + HOME_HIP_PITCH_OFFSETS.get(name, 0.0)
            + HOME_KNEE_OFFSETS.get(name, 0.0)
            for name, entry in entries
        ]
        self.limits = GaitPlayer._read_joint_limits(model)
        self.kinematics = LegKinematics(model)
        self.neutral_angles = dict(zip(JOINT_NAMES, self.home))
        self.neutral_feet = {
            leg: self.kinematics.foot(leg, self.neutral_angles) for leg in LEGS
        }
        self.ground = float(np.mean([f[2] for f in self.neutral_feet.values()])) - FOOT_RADIUS
        self.meshes = _collision_meshes(model, os.path.join(package_share, 'meshes'))

    def ticks(self, angles):
        return [
            self.neutral_ticks[i] + round(
                self.directions[i] * (angles[name] - self.home[i]) / self.rad_per_unit
            )
            for i, name in enumerate(JOINT_NAMES)
        ]

    def foot_world(self, pose, leg):
        mode, value = pose['feet'].get(leg, ('world', (0.0, 0.0, 0.0)))
        if mode == 'world':
            return self.neutral_feet[leg] + np.array(value) / 100.0
        return pose['xyz'] + _rotation(pose['rpy']) @ (np.array(value) / 100.0)

    def foot_body(self, xyz, rpy, world):
        return _rotation(rpy).T @ (world - xyz)

    def solve_leg(self, leg, target, angles, retry=True):
        names = [f'{leg}_hip_roll', f'{leg}_hip_pitch', f'{leg}_knee']
        lower = [self.limits[n][0] for n in names]
        upper = [self.limits[n][1] for n in names]
        start = np.clip([angles[n] for n in names], lower, upper)

        def error(values):
            trial = dict(angles, **dict(zip(names, values)))
            return (self.kinematics.foot(leg, trial) - target) * 100.0

        best = least_squares(error, start, bounds=(lower, upper), xtol=1e-10)
        if retry and np.linalg.norm(best.fun) > 0.05:
            # Stuck against a limit: restart from a spread of leg shapes and
            # keep the closest fit, preferring the one nearest the last pose.
            for pitch in np.linspace(lower[1], upper[1], 9)[1:-1]:
                for knee in np.linspace(lower[2], upper[2], 6)[1:-1]:
                    trial = least_squares(error, [start[0], pitch, knee],
                                          bounds=(lower, upper), xtol=1e-10)
                    fit = np.linalg.norm(trial.fun), np.linalg.norm(trial.x - start)
                    if fit[0] < np.linalg.norm(best.fun) - 0.01 or (
                            abs(fit[0] - np.linalg.norm(best.fun)) <= 0.01
                            and fit[1] < np.linalg.norm(best.x - start)):
                        best = trial
        angles.update(zip(names, best.x))
        return float(np.linalg.norm(best.fun))  # cm

    def sample(self, start, end, alpha, angles):
        """Solve the pose a fraction alpha of the way from start to end."""
        xyz = start['xyz'] + alpha * (end['xyz'] - start['xyz'])
        rpy = start['rpy'] + alpha * (end['rpy'] - start['rpy'])
        worst = 0.0
        support = []
        seated = start.get('seat') or end.get('seat')
        for leg in LEGS:
            planted = all(p['feet'].get(leg, ('world',))[0] == 'world'
                          for p in (start, end))
            if planted:
                world = (self.foot_world(start, leg)
                         + alpha * (self.foot_world(end, leg) - self.foot_world(start, leg)))
                target = self.foot_body(xyz, rpy, world)
            else:
                a = self.foot_body(start['xyz'], start['rpy'], self.foot_world(start, leg))
                b = self.foot_body(end['xyz'], end['rpy'], self.foot_world(end, leg))
                target = a + alpha * (b - a)
            error = self.solve_leg(leg, target, angles, retry=not (planted and seated))
            # A planted foot left short of the floor is fine when the shin
            # touches down instead (sitting on the hocks).
            if not (planted and seated):
                worst = max(worst, error)
            foot = xyz + _rotation(rpy) @ self.kinematics.foot(leg, angles)
            if foot[2] - FOOT_RADIUS <= self.ground + CONTACT_TOLERANCE:
                support.append(foot)
        com = xyz + _rotation(rpy) @ self.kinematics.centre_of_mass(angles)
        points = self.contact_points(xyz, rpy, angles)
        support += list(points[points[:, 2] <= self.ground + CONTACT_TOLERANCE])
        return worst, _support_margin(com[:2], [w[:2] for w in support])

    def contact_points(self, xyz, rpy, angles):
        """World points of the base and shin collision meshes."""
        rotation = _rotation(rpy)
        clouds = []
        for link, vertices in self.meshes.items():
            position, link_rotation = self.kinematics.link_frame(link, angles)
            clouds.append(xyz + (rotation @ (position[:, None] + link_rotation @ vertices.T)).T)
        return np.vstack(clouds)

    def seat(self, pose, angles):
        """Lower a seated pose until its lowest mesh point presses the floor."""
        if not pose.get('seat'):
            return pose
        pose = dict(pose, xyz=pose['xyz'].copy())
        for _ in range(6):
            self.sample(pose, pose, 1.0, angles)
            lowest = self.contact_points(pose['xyz'], pose['rpy'], angles)[:, 2].min()
            shift = self.ground - pose['seat'] / 100.0 - lowest
            if abs(shift) < 1e-4:
                break
            pose['xyz'][2] += shift
        return pose


def _read_stl(path):
    with open(path, 'rb') as stl:
        data = stl.read()
    count = struct.unpack('<I', data[80:84])[0]
    triangles = np.frombuffer(
        data[84:84 + 50 * count],
        dtype=np.dtype([('normal', '<3f4'), ('vertices', '<9f4'), ('attr', '<u2')]),
    )
    return np.unique(triangles['vertices'].reshape(-1, 3).astype(float), axis=0)


def _collision_meshes(model_path, mesh_dir, keep=400):
    """Return {link: (N, 3) mesh points in the link frame} for mesh collisions."""
    meshes = {}
    for link in ET.parse(model_path).getroot().findall('link'):
        for collision in link.findall('collision'):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                continue
            origin = collision.find('origin')
            xyz = np.array([float(v) for v in origin.get('xyz').split()])
            rpy = [float(v) for v in origin.get('rpy').split()]
            points = _read_stl(os.path.join(mesh_dir, os.path.basename(mesh.get('filename'))))
            points = points[::max(1, len(points) // keep)]
            meshes[link.get('name')] = xyz + points @ _rotation(rpy).T
    return meshes


def _support_margin(point, feet):
    """Signed distance (cm) from point to the edge of the support polygon."""
    points = sorted({(round(float(f[0]), 6), round(float(f[1]), 6)) for f in feet})
    if len(points) < 3:
        return float('nan')

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    hull = []
    for sweep in (points, points[::-1]):  # Andrew's monotone chain
        start = len(hull)
        for p in sweep:
            while len(hull) >= start + 2 and cross(hull[-2], hull[-1], p) <= 0:
                hull.pop()
            hull.append(p)
        hull.pop()
    margin = math.inf
    for a, b in zip(hull, hull[1:] + hull[:1]):
        a, b = np.array(a), np.array(b)
        edge = b - a
        normal = np.array([-edge[1], edge[0]]) / np.linalg.norm(edge)
        margin = min(margin, float(normal @ (point - a)))
    return 100.0 * margin


def _smooth(alpha):
    return alpha * alpha * (3.0 - 2.0 * alpha)


def _max_speed_alphas(solver, start, end, angles):
    """Row fractions that move start->end with the busiest joint at full speed."""
    trial = dict(angles)
    fractions = np.linspace(0.0, 1.0, MAX_SPEED_SAMPLES + 1)
    ticks = [solver.ticks(trial)]
    for alpha in fractions[1:]:
        solver.sample(start, end, alpha, trial)
        ticks.append(solver.ticks(trial))
    busiest = np.abs(np.diff(np.array(ticks), axis=0)).max(axis=1)
    times = np.concatenate(([0.0], np.cumsum(busiest))) / MAX_SPEED_TICKS_PER_SECOND
    steps = max(1, math.ceil(times[-1] / ROW_PERIOD))
    return list(np.interp(np.linspace(0.0, times[-1], steps + 1)[1:], times, fractions))


def build_action(solver, keyframes):
    """Return (tick rows, report dict) for a keyframe list starting at neutral."""
    angles = dict(solver.neutral_angles)
    rows = [solver.ticks(angles)]
    snaps = set()  # rows that jump on purpose; left out of the speed check
    worst_error, worst_margin = 0.0, math.inf
    previous = NEUTRAL
    for seconds, target in keyframes:
        target = solver.seat(target, dict(angles))
        if seconds == 0:
            trial = dict(angles)
            solver.sample(previous, target, 1.0, trial)
            distance = max(abs(a - b) for a, b in zip(solver.ticks(trial), rows[-1]))
            snaps.add(len(rows))
            alphas = [1.0] * (1 + math.ceil(distance / SNAP_TICKS_PER_SECOND / ROW_PERIOD))
        elif seconds is None:
            alphas = _max_speed_alphas(solver, previous, target, angles)
        else:
            steps = max(1, round(seconds / ROW_PERIOD))
            alphas = [_smooth(step / steps) for step in range(1, steps + 1)]
        for alpha in alphas:
            error, margin = solver.sample(previous, target, alpha, angles)
            worst_error = max(worst_error, error)
            if not math.isnan(margin):
                worst_margin = min(worst_margin, margin)
            rows.append(solver.ticks(angles))
        previous = target
    speed = max(
        abs(a - b) for i, (first, second) in enumerate(zip(rows, rows[1:]), 1)
        if i not in snaps for a, b in zip(first, second)
    ) / ROW_PERIOD
    return rows, {
        'seconds': (len(rows) - 1) * ROW_PERIOD,
        'ik_error_cm': worst_error,
        'support_margin_cm': worst_margin,
        'peak_ticks_per_second': speed,
        'tick_range': (min(map(min, rows)), max(map(max, rows))),
    }


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('actions', nargs='*', metavar='ACTION',
                        help=f'Actions to build (default all): {", ".join(ACTION_NAMES)}.')
    parser.add_argument('--output-dir', default=os.path.join('src', 'perro', 'config'),
                        help='Folder for action_<name>.txt (default src/perro/config).')
    options = parser.parse_args(args)
    unknown = sorted(set(options.actions) - set(ACTION_NAMES))
    if unknown:
        parser.error(f'unknown action(s) {unknown}; choose from {list(ACTION_NAMES)}')

    solver = PoseSolver(get_package_share_directory('perro'))
    os.makedirs(options.output_dir, exist_ok=True)
    keyframes = actions(solver.ground)
    for name in options.actions or ACTION_NAMES:
        rows, report = build_action(solver, keyframes[name])
        bad = [t for row in rows for t in row if not 0 <= t <= 1023]
        if bad:
            raise SystemExit(f'{name}: ticks out of range {bad[:5]}')
        path = os.path.join(options.output_dir, f'action_{name}.txt')
        with open(path, 'w', encoding='utf-8') as out:
            out.write(''.join(_format_front_row(row) + '\n' for row in rows))
        notes = []
        if report['ik_error_cm'] > 0.3:
            notes.append('IK could not reach some targets')
        if report['support_margin_cm'] < 1.0:
            notes.append('centre of mass near/outside the feet')
        if report['peak_ticks_per_second'] > AX12A_MAX_TICKS_PER_SECOND:
            notes.append('faster than an AX-12A')
        print(f'{name:>10}: {path}, {len(rows)} rows = {report["seconds"]:.1f} s, '
              f'IK error {report["ik_error_cm"]:.2f} cm, support margin '
              f'{report["support_margin_cm"]:.1f} cm, peak '
              f'{report["peak_ticks_per_second"]:.0f} ticks/s, ticks '
              f'{report["tick_range"][0]}-{report["tick_range"][1]}'
              + (f'  <- {"; ".join(notes)}' if notes else ''))


if __name__ == '__main__':
    main()
