#!/usr/bin/env python3
"""Export the hardware sequence files for every Perro action.

Each action's source sequence (the original MATLAB-generated front.txt,
back.txt, l_left.txt, ...) is re-centred so every servo's cycle average sits
on the stance (default: the neutral pose, hardware_home_ticks), its motion is
scaled by the step scale, and the result is written as a <name>_corrected.txt
file in the same wrapper + Dynamixel sync-write format, with checksums.

perro_hw.py --motion <action> plays these files on the robot, and the
simulation (gait_player motion:=..., teleop_gait) uses the same files after a
colcon build.
"""

import argparse
import os
import sys

from perro_hw import (
    AX12A_MAX_TICKS_PER_SECOND,
    load_neutral,
    load_sequence,
    MOTION_FILES,
    new_stance,
    PACKET_HEADER,
    PerroError,
    WRAPPER_HEADER,
)


CONFIG_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'src', 'perro', 'config',
)
# action -> (source sequence, default step scale). The defaults reproduce the
# files currently in src/perro/config.
ACTIONS = {
    'forward': ('front.txt', 0.7),
    'backward': ('back.txt', 0.8),
    'left': ('l_left.txt', 0.8),
    'right': ('l_right.txt', 0.8),
    'turn_left': ('t_left.txt', 0.8),
    'turn_right': ('t_right.txt', 0.8),
}


def centre_frames(frames, stance, step_scale):
    """Scale each joint about its cycle mean and centre it on the stance."""
    means = [sum(column) / len(frames) for column in zip(*frames)]
    centred = [
        [base + round(step_scale * (tick - mean))
         for base, tick, mean in zip(stance, frame, means)]
        for frame in frames
    ]
    for row, frame in enumerate(centred, start=1):
        bad = [f'ID {i + 1}={t}' for i, t in enumerate(frame) if not 0 <= t <= 1023]
        if bad:
            raise PerroError(f'row {row} leaves the 0..1023 tick range: {bad}')
    return centred


def format_row(ticks):
    """Return one front.txt-format CSV row for 12 servo ticks."""
    packet = list(PACKET_HEADER)
    for servo_id, tick in enumerate(ticks, start=1):
        packet += [servo_id, tick & 255, tick >> 8]
    packet.append(255 - (sum(packet[2:]) & 255))
    return ','.join(str(value) for value in WRAPPER_HEADER + tuple(packet))


def describe(frames, stance):
    step = max(
        abs(a - b)
        for first, second in zip(frames, frames[1:] + frames[:1])
        for a, b in zip(first, second)
    )
    min_cycle = step * len(frames) / AX12A_MAX_TICKS_PER_SECOND
    entry = max(abs(a - b) for a, b in zip(frames[0], stance))
    return (f'ticks {min(map(min, frames))}-{max(map(max, frames))}, '
            f'max row step {step}, row 1 is {entry} ticks from stance, '
            f'full AX-12A tracking at cycle >= {min_cycle:.1f} s')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('motions', nargs='*', metavar='ACTION',
                        help=f'Actions to export (default all): {", ".join(ACTIONS)}.')
    parser.add_argument('--step-scale', type=float,
                        help='Step scale for every exported action (default: '
                        'per action, forward 0.7, others 0.8).')
    parser.add_argument('--stance', choices=('old', 'new'), default='old',
                        help='Centre on the old neutral pose (default) or the '
                        'taller new stance.')
    parser.add_argument('--source-dir', default=CONFIG_DIR,
                        help='Folder with the source sequences (front.txt, ...).')
    parser.add_argument('--output-dir', default=CONFIG_DIR,
                        help='Folder to write *_corrected.txt into.')
    parser.add_argument('--servo-map', default=os.path.join(CONFIG_DIR, 'servo_map.yaml'),
                        help='servo_map.yaml with hardware_home_ticks.')
    parser.add_argument('--dry-run', action='store_true',
                        help='Show what would be written without writing.')
    options = parser.parse_args()
    unknown = sorted(set(options.motions) - ACTIONS.keys())
    if unknown:
        parser.error(f'unknown action(s) {unknown}; choose from {list(ACTIONS)}')
    if options.step_scale is not None and options.step_scale <= 0:
        parser.error('--step-scale must be positive.')

    try:
        neutral = load_neutral(options.servo_map)
        stance = new_stance(neutral) if options.stance == 'new' else neutral
        print(f'Stance ({options.stance}): {stance}')
        os.makedirs(options.output_dir, exist_ok=True)
        for action in options.motions or ACTIONS:
            source, default_scale = ACTIONS[action]
            scale = options.step_scale or default_scale
            frames = centre_frames(
                load_sequence(os.path.join(options.source_dir, source)),
                stance, scale,
            )
            output = os.path.join(options.output_dir, MOTION_FILES[action])
            if not options.dry_run:
                with open(output, 'w', encoding='utf-8') as out:
                    out.write(''.join(format_row(frame) + '\n' for frame in frames))
                if load_sequence(output) != frames:
                    raise PerroError(f'{output} did not read back correctly.')
            print(f'{action:>10}: {source} x{scale} -> '
                  f'{os.path.relpath(output)}'
                  f'{" (dry run)" if options.dry_run else ""}\n'
                  f'{"":>12}{len(frames)} rows, {describe(frames, stance)}')
    except (PerroError, OSError) as error:
        print(f'ERROR: {error}')
        return 1
    if not options.dry_run and os.path.abspath(options.output_dir) == CONFIG_DIR:
        print('Simulation picks these up after: cd ~/perro_v2 && colcon build '
              '--packages-select perro')
    return 0


if __name__ == '__main__':
    sys.exit(main())
