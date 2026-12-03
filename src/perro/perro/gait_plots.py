"""Plots of a recorded gait run: body path, feet and joint angles."""

import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from perro.kinematics import LEGS  # noqa: E402


LEG_COLOURS = {'FL': '#1f77b4', 'FR': '#d62728', 'RR': '#2ca02c', 'RL': '#ff7f0e'}


def _rotate(points, yaw):
    """Rotate (N, 2) points by -yaw so the initial heading is +x."""
    cos, sin = math.cos(yaw), math.sin(yaw)
    return np.column_stack([
        cos * points[:, 0] + sin * points[:, 1],
        -sin * points[:, 0] + cos * points[:, 1],
    ])


def _yaw(quaternions):
    x, y, z, w = quaternions.T
    return np.unwrap(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def _body_to_world(feet, positions, quaternions):
    """Transform (N, 3) base-frame points to world using the body poses."""
    x, y, z, w = quaternions.T
    rotation = np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], 1)
    return positions + np.einsum('nij,nj->ni', rotation, feet)


def _shade_phases(axis, timeline):
    axis.axvspan(timeline['hold_start'], timeline['blend_start'],
                 color='0.85', label='neutral hold')
    axis.axvspan(timeline['blend_start'], timeline['blend_end'],
                 color='#ffe9b3', label=timeline.get('blend_label', 'fade-in'))
    for boundary in timeline['cycle_starts']:
        axis.axvline(boundary, color='0.6', linewidth=0.6, linestyle=':')


def _resample(times, values, new_times):
    return np.column_stack([
        np.interp(new_times, times, values[:, column])
        for column in range(values.shape[1])
    ])


def summarise(record):
    """Return per-cycle yaw / lateral drift numbers as text lines."""
    timeline = record['timeline']
    odom_t = record['odom_t']
    if len(odom_t) < 2:
        return ['No body pose received (is /model/perro/odometry bridged?).']
    yaw = _yaw(record['odom_q'])
    start = timeline['blend_start']
    yaw0 = np.interp(start, odom_t, yaw)
    origin = np.array([
        np.interp(start, odom_t, record['odom_p'][:, axis]) for axis in (0, 1)
    ])
    local = _rotate(record['odom_p'][:, :2] - origin, yaw0)
    cycle_starts = list(timeline['cycle_starts'])
    first_cycle = cycle_starts[0] if cycle_starts else timeline['blend_end']
    edges = [start] if first_cycle > start + 1e-6 else []
    edges += [t for t in cycle_starts if t <= odom_t[-1]] + [odom_t[-1]]
    labels = ([timeline.get('blend_label', 'start')] if edges[0] == start
              and first_cycle > start + 1e-6 else [])
    labels += [f'cycle {number}' for number in range(1, len(edges))]
    lines = [f'{"segment":>14}  {"forward cm":>10}  {"lateral cm":>10}  {"yaw deg":>8}']
    for label, begin, end in zip(labels, edges, edges[1:]):
        if end - begin < 1e-3:
            continue
        d = [np.interp(end, odom_t, local[:, a]) - np.interp(begin, odom_t, local[:, a])
             for a in (0, 1)]
        dyaw = np.interp(end, odom_t, yaw) - np.interp(begin, odom_t, yaw)
        lines.append(f'{label:>14}  {100 * d[0]:>10.1f}  {100 * d[1]:>10.1f}  '
                     f'{math.degrees(dyaw):>8.1f}')
    return lines


def save_plots(record, joint_names, kinematics, output_dir):
    """Write trajectory.png, feet.png, joints.png and summary.txt."""
    os.makedirs(output_dir, exist_ok=True)
    timeline = record['timeline']
    cmd_t, cmd_q = record['cmd_t'], record['cmd_q']
    js_t, js_q = record['js_t'], record['js_q']
    odom_t, odom_p, odom_q = record['odom_t'], record['odom_p'], record['odom_q']
    have_odom = len(odom_t) > 1
    written = []

    # Body path vs. the straight line along the heading at gait start.
    if have_odom:
        yaw = _yaw(odom_q)
        start = timeline['blend_start']
        yaw0 = np.interp(start, odom_t, yaw)
        origin = np.array([np.interp(start, odom_t, odom_p[:, a]) for a in (0, 1)])
        local = _rotate(odom_p[:, :2] - origin, yaw0)
        figure, axes = plt.subplots(3, 1, figsize=(11, 12),
                                    gridspec_kw={'height_ratios': [2, 1, 1]})
        walking = odom_t >= start
        axes[0].plot([0, max(local[walking, 0].max(), 0.05)], [0, 0], 'k--',
                     label='desired (straight along initial heading)')
        axes[0].plot(local[walking, 0], local[walking, 1], color='#6a3d9a',
                     linewidth=2, label='actual body path')
        if len(js_t) > 1:
            feet = kinematics.feet(joint_names, js_q)
            pose_p = _resample(odom_t, odom_p, js_t)
            pose_q = _resample(odom_t, odom_q, js_t)
            pose_q /= np.linalg.norm(pose_q, axis=1, keepdims=True)
            on_walk = js_t >= start
            for leg in LEGS:
                world = _body_to_world(feet[leg], pose_p, pose_q)
                track = _rotate(world[on_walk, :2] - origin, yaw0)
                axes[0].plot(track[:, 0], track[:, 1], color=LEG_COLOURS[leg],
                             linewidth=0.7, alpha=0.7, label=f'{leg} foot track')
        axes[0].set_aspect('equal', adjustable='datalim')
        axes[0].set_xlabel('forward along initial heading (m)')
        axes[0].set_ylabel('left (m)')
        axes[0].set_title('Top view from gait start: body and foot tracks')
        axes[0].legend(fontsize=8, loc='best')
        axes[0].grid(alpha=0.3)
        for axis, values, label in (
            (axes[1], 100 * local[:, 1], 'lateral deviation (cm, + = left)'),
            (axes[2], np.degrees(yaw - yaw0), 'heading change (deg, + = left)'),
        ):
            _shade_phases(axis, timeline)
            axis.plot(odom_t, values, color='#6a3d9a')
            axis.axhline(0, color='k', linewidth=0.6)
            axis.set_ylabel(label)
            axis.grid(alpha=0.3)
        axes[1].legend(fontsize=8, loc='upper left')
        axes[2].set_xlabel('sim time (s); dotted lines = start of each cycle')
        figure.tight_layout()
        figure.savefig(os.path.join(output_dir, 'trajectory.png'), dpi=110)
        plt.close(figure)
        written.append('trajectory.png')

    # Foot positions relative to the body, commanded vs actual.
    if len(cmd_t) > 1 and len(js_t) > 1:
        commanded = kinematics.feet(joint_names, cmd_q)
        actual = kinematics.feet(joint_names, js_q)
        figure, axes = plt.subplots(4, 2, figsize=(14, 12), sharex=True)
        for row, leg in enumerate(LEGS):
            for column, (axis_index, label) in enumerate(
                ((0, 'fore-aft x (cm)'), (2, 'height z (cm)'))
            ):
                axis = axes[row][column]
                _shade_phases(axis, timeline)
                axis.plot(cmd_t, 100 * commanded[leg][:, axis_index], 'k--',
                          linewidth=0.9, label='commanded')
                axis.plot(js_t, 100 * actual[leg][:, axis_index],
                          color=LEG_COLOURS[leg], label='actual')
                axis.set_ylabel(f'{leg} {label}')
                axis.grid(alpha=0.3)
        axes[0][0].legend(fontsize=8, loc='upper left')
        axes[0][0].set_title('Foot tip relative to body, fore-aft')
        axes[0][1].set_title('Foot tip relative to body, height')
        for axis in axes[-1]:
            axis.set_xlabel('sim time (s)')
        figure.tight_layout()
        figure.savefig(os.path.join(output_dir, 'feet.png'), dpi=110)
        plt.close(figure)
        written.append('feet.png')

    # Joint angles, commanded vs actual.
    if len(cmd_t) > 1 and len(js_t) > 1:
        figure, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
        for index, name in enumerate(joint_names):
            axis = axes[index // 3][index % 3]
            _shade_phases(axis, timeline)
            axis.plot(cmd_t, np.degrees(cmd_q[:, index]), 'k--', linewidth=0.9,
                      label='commanded')
            axis.plot(js_t, np.degrees(js_q[:, index]),
                      color=LEG_COLOURS[name[:2]], label='actual')
            axis.set_title(name, fontsize=10)
            axis.set_ylabel('deg')
            axis.grid(alpha=0.3)
        axes[0][0].legend(fontsize=8, loc='upper left')
        for axis in axes[-1]:
            axis.set_xlabel('sim time (s)')
        figure.tight_layout()
        figure.savefig(os.path.join(output_dir, 'joints.png'), dpi=110)
        plt.close(figure)
        written.append('joints.png')

    lines = summarise(record)
    with open(os.path.join(output_dir, 'summary.txt'), 'w', encoding='utf-8') as out:
        out.write('\n'.join(lines) + '\n')
    np.savez(os.path.join(output_dir, 'record.npz'),
             cmd_t=cmd_t, cmd_q=cmd_q, js_t=js_t, js_q=js_q,
             odom_t=odom_t, odom_p=odom_p, odom_q=odom_q,
             joint_names=np.array(joint_names))
    written += ['summary.txt', 'record.npz']
    return written, lines
