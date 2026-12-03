#!/usr/bin/env python3
"""Physics simulation of Perro motion files in MuJoCo, with servo models. No ROS.

  python simulate.py run                                  # AX-12A, prints results
  python simulate.py run --servo ax18a --video run_ax18a.mp4
  python simulate.py run --compare ax12a ax18a mx28 --video run_compare.mp4
  python simulate.py run --servo ax12a --slowdown 4 --video run_slow.mp4
  python simulate.py run run_upright --servo ax18a_legs --video run_vs_upright.mp4
  python simulate.py forward --cycles 3                   # walks too

Servos: ax12a, ax18a, mx28 (12 V), mx28_14v (14.8 V), or ax18a_legs (AX-12A
on hip roll, AX-18A on hip pitch and knee). The motion is played
open loop, row by row every 20 ms, as perro_hw.py sends it to the robot.
"""

import argparse
import math
import os

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import perro_mujoco as pm

WALKS = {
    'forward': 'front_corrected.txt', 'backward': 'back_corrected.txt',
    'left': 'l_left_corrected.txt', 'right': 'l_right_corrected.txt',
    'turn_left': 't_left_corrected.txt', 'turn_right': 't_right_corrected.txt',
}
WALK_PERIODS = {'forward': 1.0, 'backward': 1.0}  # s per pass; others 2.0


def resolve(motion, cycles):
    """Return (rows at 20 ms, title)."""
    if motion in WALKS:
        rows = pm.load_rows(os.path.join(pm.CONFIG, WALKS[motion]))
        period = WALK_PERIODS.get(motion, 2.0)
        count = round(cycles * period / pm.ROW_PERIOD)
        return [rows[int(i * len(rows) * pm.ROW_PERIOD / period) % len(rows)]
                for i in range(count)], f'{motion} walk'
    path = motion if os.path.isfile(motion) else os.path.join(pm.CONFIG, f'action_{motion}.txt')
    if not os.path.isfile(path):
        raise SystemExit(f'No motion "{motion}": give an action name, a walk '
                         f'({", ".join(WALKS)}) or a file path.')
    name = os.path.splitext(os.path.basename(path))[0]
    return pm.load_rows(path), name[len('action_'):] if name.startswith('action_') else name


def summary(result):
    fell = f'fell at {result["fell_at_s"]:.1f} s' if result['fell_at_s'] else 'stayed up'
    return (f'{result["servo"]:26s} {100 * result["forward_m"]:6.1f} cm forward '
            f'(best 1 s: {100 * result["top_speed_m_s"]:4.1f} cm/s), '
            f'{100 * result["sideways_m"]:+5.1f} cm sideways, turned {result["yaw_deg"]:+5.1f} deg, '
            f'airborne {100 * result["airborne_fraction"]:4.1f}% '
            f'(longest {result["longest_flight_ms"]:.0f} ms), '
            f'roll {result["max_roll_deg"]:4.1f} pitch {result["max_pitch_deg"]:4.1f} deg, '
            f'servos flat out {100 * result["saturated_fraction"]:4.1f}%, {fell}')


def label(frames, lines, fps, slowdown, results):
    """Stamp each frame with the servo name, time, distance and air time."""
    font = ImageFont.load_default(size=18)
    out = []
    log = results['log']
    for index, frame in enumerate(frames):
        t = index / (fps * slowdown)
        image = Image.fromarray(frame)
        draw = ImageDraw.Draw(image)
        x = np.interp(t, log['t'], log['xyz'][:, 0]) - log['xyz'][0, 0]
        k = min(len(log['t']) - 1, int(np.searchsorted(log['t'], t)))
        roll = math.degrees(np.interp(t, log['t'], log['rpy'][:, 0]))
        text = f'{lines}  t={t:4.2f}s  x={100 * x:5.1f}cm  roll={roll:+5.1f}'
        if log['airborne'][k]:
            text += '  AIRBORNE'
        draw.rectangle([0, 0, image.width, 34], fill=(255, 255, 255))
        draw.text((12, 6), text, fill=(20, 20, 20), font=font)
        out.append(np.asarray(image))
    return out


def write(path, frames, fps):
    if path.lower().endswith('.mp4'):
        imageio.mimsave(path, frames, fps=fps, codec='libx264', quality=8, macro_block_size=1)
    else:
        imageio.mimsave(path, frames, duration=1000.0 / fps, loop=0)
    print(f'Wrote {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('motion', nargs='+',
                        help='Action name (run, trot_forward, ...), walk or file path; '
                             'several are stacked in the video.')
    parser.add_argument('--servo', default='ax12a', choices=pm.FITS)
    parser.add_argument('--compare', nargs='+', choices=pm.FITS,
                        help='Run several servo types; with --video, stacks them.')
    parser.add_argument('--cycles', type=float, default=3, help='Walk passes (default 3).')
    parser.add_argument('--video', help='Write an .mp4 or .gif.')
    parser.add_argument('--slowdown', type=float, default=1.0, help='Slow motion factor.')
    parser.add_argument('--fps', type=int, default=30)
    options = parser.parse_args()

    motions = [resolve(motion, options.cycles) for motion in options.motion]
    servos = options.compare or [options.servo]
    size = (960, 540) if len(servos) * len(motions) == 1 else (640, 360)
    stacked = []
    for rows, title in motions:
        for servo in servos:
            result = pm.simulate(rows, servo, render=bool(options.video), fps=options.fps,
                                 slowdown=options.slowdown, width=size[0], height=size[1])
            print(f'{title:12s} {summary(result)}')
            if options.video:
                stacked.append(label(result['frames'], f'{title}  {result["servo"]}',
                                     options.fps, options.slowdown, result))
    if options.video:
        count = max(len(frames) for frames in stacked)
        write(options.video, [np.vstack([frames[min(i, len(frames) - 1)] for frames in stacked])
                              for i in range(count)], options.fps)


if __name__ == '__main__':
    main()
