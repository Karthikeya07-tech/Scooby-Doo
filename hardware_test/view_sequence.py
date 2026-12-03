#!/usr/bin/env python3
"""3D viewer for Perro motion files: no ROS, Gazebo or robot needed.

Plays any front.txt-format file (walks and action_*.txt) on the URDF leg
kinematics with matplotlib. The files hold joint ticks only, so the body pose
is worked out from the feet: the feet nearest the floor are taken as planted,
the body is tilted to stand on them and slid so they do not move. There is no
physics, so slipping or tipping over is not shown.

  python view_sequence.py trot_forward            # action_trot_forward.txt
  python view_sequence.py forward --cycles 3      # walk (front_corrected.txt)
  python view_sequence.py path/to/file.txt --frame-period 0.02
  python view_sequence.py trot_forward --save trot_forward.mp4   # or .gif

Keys: space = play/pause, left/right = step one frame.
"""

import argparse
from itertools import combinations
import math
import os
import sys

import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter
from matplotlib.widgets import Slider
import numpy as np
import yaml

WORKSPACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PACKAGE = os.path.join(WORKSPACE, 'src', 'perro')
CONFIG = os.path.join(PACKAGE, 'config')
sys.path.insert(0, PACKAGE)
from perro.kinematics import LEGS, LegKinematics  # noqa: E402

WRAPPER_HEADER = (0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6)
PACKET_HEADER = (255, 255, 254, 40, 131, 30, 2)
JOINT_NAMES = (
    'FL_hip_roll', 'FL_hip_pitch', 'FL_knee',
    'FR_hip_roll', 'FR_hip_pitch', 'FR_knee',
    'RR_hip_roll', 'RR_hip_pitch', 'RR_knee',
    'RL_hip_roll', 'RL_hip_pitch', 'RL_knee',
)
# Must match HOME_HIP_PITCH_OFFSETS / HOME_KNEE_OFFSETS in perro/gait_player.py.
HOME_OFFSETS = {
    'FL_hip_pitch': math.pi, 'FR_hip_pitch': -math.pi,
    'RR_hip_pitch': math.pi, 'RL_hip_pitch': -math.pi,
    'FL_knee': -math.pi / 2, 'FR_knee': math.pi / 2,
    'RR_knee': -math.pi / 2, 'RL_knee': math.pi / 2,
}
# Walk name -> (file, seconds per pass), as in docs/ACTIONS.md.
WALKS = {
    'forward': ('front_corrected.txt', 1.0),
    'backward': ('back_corrected.txt', 1.0),
    'left': ('l_left_corrected.txt', 2.0),
    'right': ('l_right_corrected.txt', 2.0),
    'turn_left': ('t_left_corrected.txt', 2.0),
    'turn_right': ('t_right_corrected.txt', 2.0),
}
ACTION_ROW_PERIOD = 0.02
FOOT_RADIUS = 0.006   # m, foot-tip sphere
CONTACT_BAND = 0.005  # m; feet this close to the lowest one can be planted
ON_FLOOR = 0.0015     # m; feet this close to the floor plane are on it
# m per row; a planted foot rising or dropping faster than this relative to
# the lowest foot is lifting off or landing, and is not used to track how far
# the body moved.
STILL_FOOT = 0.001
BODY_BOX = np.array([[-0.100, -0.048, 0.0], [0.096, -0.048, 0.0], [0.096, 0.048, 0.0],
                     [-0.100, 0.048, 0.0], [-0.100, -0.048, 0.036], [0.096, -0.048, 0.036],
                     [0.096, 0.048, 0.036], [-0.100, 0.048, 0.036]])
BOX_EDGES = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
             (0, 4), (1, 5), (2, 6), (3, 7))
NOSE = np.array([[0.096, -0.016, 0.010], [0.118, 0.0, 0.018], [0.096, 0.016, 0.010]])
VIEW_HALF_X, VIEW_HALF_Y, VIEW_HEIGHT = 0.24, 0.16, 0.22  # m around the body
LEG_COLORS = {'FL': 'tab:blue', 'RL': 'tab:blue', 'FR': 'tab:gray', 'RR': 'tab:gray'}


def load_sequence(path):
    frames = []
    with open(path, encoding='utf-8') as sequence_file:
        for line_number, line in enumerate(sequence_file, start=1):
            if not line.strip():
                continue
            values = [int(value) for value in line.split(',')]
            packet = values[17:]
            if (len(values) != 61 or tuple(values[:17]) != WRAPPER_HEADER
                    or tuple(packet[:7]) != PACKET_HEADER):
                raise SystemExit(f'{path}:{line_number}: not a front.txt-format row.')
            ticks = {}
            for index in range(12):
                servo_id, low, high = packet[7 + index * 3:10 + index * 3]
                ticks[servo_id] = low + (high << 8)
            frames.append([ticks[servo_id] for servo_id in range(1, 13)])
    if not frames:
        raise SystemExit(f'{path} contains no rows.')
    return frames


def resolve(motion, cycles, frame_period):
    """Return (path, rows repeated for cycles, seconds per row, title)."""
    if motion in WALKS:
        name, period = WALKS[motion]
        rows = load_sequence(os.path.join(CONFIG, name))
        return rows * cycles, frame_period or period / len(rows), f'{motion} walk'
    path = motion if os.path.isfile(motion) else os.path.join(CONFIG, f'action_{motion}.txt')
    if not os.path.isfile(path):
        actions = sorted(f[7:-4] for f in os.listdir(CONFIG) if f.startswith('action_'))
        raise SystemExit(f'No motion "{motion}". Walks: {", ".join(WALKS)}. '
                         f'Actions: {", ".join(actions)}. Or give a file path.')
    return load_sequence(path), frame_period or ACTION_ROW_PERIOD, os.path.basename(path)


class Skeleton:
    """Ticks -> body-frame joint points, from the URDF."""

    def __init__(self):
        with open(os.path.join(CONFIG, 'servo_map.yaml'), encoding='utf-8') as f:
            servo_map = yaml.safe_load(f)
        joints = servo_map['joints']
        self.neutral = servo_map['hardware_home_ticks']
        self.rad_per_unit = servo_map['rad_per_unit']
        self.directions = [joints[n]['direction'] for n in JOINT_NAMES]
        self.home = [joints[n]['default_rad'] + HOME_OFFSETS.get(n, 0.0) for n in JOINT_NAMES]
        self.kinematics = LegKinematics(os.path.join(PACKAGE, 'urdf', 'perro.urdf.xacro'))

    def pose(self, ticks):
        """Return ({leg: (4, 3) hip, thigh, knee, foot tip}, centre of mass) in base_link (m)."""
        angles = {
            name: self.home[i]
            + self.directions[i] * (ticks[i] - self.neutral[i]) * self.rad_per_unit
            for i, name in enumerate(JOINT_NAMES)
        }
        legs = {}
        for leg in LEGS:
            points = [self.kinematics.link_frame(f'{leg}_{link}', angles)[0]
                      for link in ('hip_link', 'thigh_link', 'shin_link')]
            points.append(self.kinematics.foot(leg, angles))
            legs[leg] = np.array(points)
        return legs, self.kinematics.centre_of_mass(angles)


def _rotation(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _plane(points):
    """Unit normal (pointing from the floor to the body) and offset of a plane fit."""
    centre = points.mean(axis=0)
    normal = np.linalg.svd(points - centre)[2][-1]
    if normal @ -centre < 0:
        normal = -normal
    return normal, float(normal @ centre)


def _inside(point, triangle, normal):
    """Whether point, seen along normal, falls inside triangle."""
    signs = [normal @ np.cross(triangle[(i + 1) % 3] - triangle[i], point - triangle[i])
             for i in range(3)]
    return all(s >= 0 for s in signs) or all(s <= 0 for s in signs)


def _ground(feet, com, normal, reference):
    """Floor plane under the feet, given the previous frame's floor normal.

    All four feet on one plane: that is the floor. Otherwise feet more than
    CONTACT_BAND above the lowest are in the air, and the body rests on the
    three-foot triangle with no foot below it, preferring the one around the
    centre of mass (it would tip onto it). With only two feet down (a trot)
    the floor runs through both, tilted as little as possible from the
    reference (standing) floor.
    """
    planes = []
    for triangle in combinations(range(4), 3):
        plane_normal, offset = _plane(feet[list(triangle)])
        gaps = feet @ plane_normal - offset
        if gaps.min() < -0.0005:
            continue
        if gaps.max() < ON_FLOOR:
            return plane_normal, offset, list(range(4))
        planes.append((triangle, plane_normal, offset))
    heights = feet @ normal
    down = [i for i in range(4) if heights[i] - heights.min() < CONTACT_BAND]
    best = None
    for triangle, plane_normal, offset in planes:
        if not set(triangle) <= set(down):
            continue
        score = (not _inside(com, feet[list(triangle)], plane_normal),
                 float(np.arccos(min(1.0, plane_normal @ normal))))
        if best is None or score < best[0]:
            best = score, plane_normal, offset
    if best is not None:
        _, normal, offset = best
        return normal, offset, [i for i in range(4) if feet[i] @ normal - offset < ON_FLOOR]
    if len(down) == 2:
        across = feet[down[1]] - feet[down[0]]
        across /= np.linalg.norm(across)
        normal = reference - (reference @ across) * across
        normal /= np.linalg.norm(normal)
    return normal, float(np.mean(feet[down] @ normal)), down


def body_poses(frames):
    """Estimate (position, rotation, planted legs) per frame from the feet."""
    feet0 = np.array([frames[0][0][leg][-1] for leg in LEGS])
    normal, offset = _plane(feet0)
    reference = normal
    x = y = yaw = 0.0
    world_prev, planted_prev, lift_prev = None, set(), np.zeros(4)
    poses = []
    for legs, com in frames:
        feet = np.array([legs[leg][-1] for leg in LEGS])
        normal, offset, planted = _ground(feet, com, normal, reference)
        lift = feet @ normal - offset
        held = [i for i in planted if i in planted_prev
                and abs(lift[i] - lift_prev[i]) < STILL_FOOT]
        lift_prev = lift
        pitch = math.asin(max(-1.0, min(1.0, -normal[0])))
        roll = math.atan2(normal[1], normal[2])
        z = FOOT_RADIUS - offset
        tilted = feet @ _rotation(roll, pitch, 0.0).T
        if len(held) >= 2:
            a = tilted[held, :2] - tilted[held, :2].mean(axis=0)
            b = world_prev[held, :2] - world_prev[held, :2].mean(axis=0)
            yaw = math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]),
                             np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
            spin = _rotation(0.0, 0.0, yaw)[:2, :2]
            x, y = world_prev[held, :2].mean(axis=0) - spin @ tilted[held, :2].mean(axis=0)
        elif len(held) == 1:
            spin = _rotation(0.0, 0.0, yaw)[:2, :2]
            x, y = world_prev[held[0], :2] - spin @ tilted[held[0], :2]
        position = np.array([x, y, z])
        rotation = _rotation(roll, pitch, yaw)
        world_prev = position + feet @ rotation.T
        planted_prev = set(planted)
        poses.append((position, rotation, [LEGS[i] for i in planted]))
    return poses


def _video_writer(fps):
    """MP4 writer: ffmpeg on the PATH, else the one bundled with imageio-ffmpeg."""
    if not FFMpegWriter.isAvailable():
        try:
            import imageio_ffmpeg
        except ImportError:
            raise SystemExit('MP4 needs ffmpeg: pip install imageio-ffmpeg, or save a .gif.')
        plt.rcParams['animation.ffmpeg_path'] = imageio_ffmpeg.get_ffmpeg_exe()
    return FFMpegWriter(fps=fps, codec='libx264', extra_args=['-pix_fmt', 'yuv420p'])


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('motion', help='Action name (trot_forward, sit, ...), walk name '
                        f'({", ".join(WALKS)}) or a file path.')
    parser.add_argument('--cycles', type=int, default=3, help='Walk repeats (default 3).')
    parser.add_argument('--frame-period', type=float, default=None,
                        help='Seconds per row (default 0.02 for actions, the '
                        'docs/ACTIONS.md cycle period for walks).')
    parser.add_argument('--speed', type=float, default=1.0, help='Playback speed (0.25 = slow).')
    parser.add_argument('--save', metavar='FILE.mp4|FILE.gif',
                        help='Write a video (.mp4) or GIF instead of opening a window.')
    options = parser.parse_args()

    rows, row_period, title = resolve(options.motion, options.cycles, options.frame_period)
    skeleton = Skeleton()
    frames = [skeleton.pose(row) for row in rows]
    legs_per_frame = [legs for legs, _ in frames]
    poses = body_poses(frames)
    travel = poses[-1][0] - poses[0][0]
    print(f'{title}: {len(rows)} rows, {len(rows) * row_period:.2f} s, body moved '
          f'{100 * travel[0]:+.1f} cm forward, {100 * travel[1]:+.1f} cm left')

    fig = plt.figure(figsize=(10, 6.5))
    ax = fig.add_axes([0.0, 0.08, 1.0, 0.84], projection='3d')
    ax.set_box_aspect((2 * VIEW_HALF_X, 2 * VIEW_HALF_Y, VIEW_HEIGHT))
    heading = fig.text(0.5, 0.96, '', ha='center', fontsize=11)
    ax.view_init(elev=22, azim=-60)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_zlim(0.0, VIEW_HEIGHT)
    box_lines = [ax.plot([], [], [], color='k', lw=1.2)[0] for _ in BOX_EDGES]
    nose_line = ax.plot([], [], [], color='k', lw=2)[0]
    leg_lines = {leg: ax.plot([], [], [], color=LEG_COLORS[leg], lw=2.5, marker='o',
                              markersize=3)[0] for leg in LEGS}
    prints = ax.scatter([], [], [], s=12, c='tab:orange', alpha=0.5, depthshade=False)
    ax.plot([0, 0], [-0.15, 0.15], [0, 0], color='tab:orange', ls='--', lw=1)
    slider_ax = fig.add_axes([0.12, 0.03, 0.76, 0.03])
    slider = Slider(slider_ax, 'time (s)', 0.0, (len(rows) - 1) * row_period,
                    valinit=0.0, valstep=row_period)

    footprints = []
    seen = set()
    for (position, rotation, planted), legs in zip(poses, legs_per_frame):
        prints_now = []
        for leg in planted:
            foot = position + rotation @ legs[leg][-1]
            key = (leg, round(foot[0] / 0.006), round(foot[1] / 0.006))
            if key not in seen:
                seen.add(key)
                prints_now.append(foot)
        footprints.append(prints_now)

    state = {'frame': 0, 'playing': options.save is not None, 'syncing': False}

    def draw(index):
        position, rotation, planted = poses[index]
        legs = legs_per_frame[index]
        box = position + BODY_BOX @ rotation.T
        for line, (a, b) in zip(box_lines, BOX_EDGES):
            line.set_data_3d(*box[[a, b]].T)
        nose = position + NOSE @ rotation.T
        nose_line.set_data_3d(*nose.T)
        for leg in LEGS:
            leg_lines[leg].set_data_3d(*(position + legs[leg] @ rotation.T).T)
        shown = [p for frame in footprints[:index + 1] for p in frame]
        if shown:
            shown = np.array(shown)
            prints._offsets3d = (shown[:, 0], shown[:, 1], np.zeros(len(shown)))
        ax.set_xlim(position[0] - VIEW_HALF_X, position[0] + VIEW_HALF_X)
        ax.set_ylim(position[1] - VIEW_HALF_Y, position[1] + VIEW_HALF_Y)
        up = [leg for leg in LEGS if leg not in planted]
        heading.set_text(f'{title}   t = {index * row_period:.2f} s   '
                         f'{" + ".join(up) + " up" if up else "all feet down"}   '
                         f'x = {100 * position[0]:+.1f} cm')
        if not state['syncing']:
            state['syncing'] = True
            slider.set_val(index * row_period)
            state['syncing'] = False

    def on_slider(value):
        if state['syncing']:
            return
        state['frame'] = min(len(rows) - 1, round(value / row_period))
        draw(state['frame'])
        fig.canvas.draw_idle()

    def on_key(event):
        if event.key == ' ':
            if state['frame'] >= len(rows) - 1:
                state['frame'] = 0
            state['playing'] = not state['playing']
        elif event.key in ('left', 'right'):
            state['playing'] = False
            step = 1 if event.key == 'right' else -1
            state['frame'] = max(0, min(len(rows) - 1, state['frame'] + step))
            draw(state['frame'])
            fig.canvas.draw_idle()

    def tick(_):
        if state['playing']:
            state['frame'] += 1
            if state['frame'] >= len(rows) - 1:
                state['frame'] = len(rows) - 1
                state['playing'] = False
            draw(state['frame'])
        return []

    slider.on_changed(on_slider)
    fig.canvas.mpl_connect('key_press_event', on_key)
    draw(0)
    interval_ms = 1000.0 * row_period / options.speed
    if options.save:
        state['playing'] = True
        animation = FuncAnimation(fig, lambda i: draw(i), frames=len(rows), interval=interval_ms)
        fps = min(50, round(1000 / interval_ms))
        if options.save.lower().endswith('.mp4'):
            animation.save(options.save, writer=_video_writer(fps), dpi=120)
        else:
            animation.save(options.save, writer=PillowWriter(fps=fps))
        print(f'Wrote {options.save}')
        return
    animation = FuncAnimation(fig, tick, interval=interval_ms, cache_frame_data=False)
    fig.text(0.01, 0.01, 'space: play/pause   left/right: step', fontsize=8, color='0.4')
    plt.show()
    del animation


if __name__ == '__main__':
    main()
