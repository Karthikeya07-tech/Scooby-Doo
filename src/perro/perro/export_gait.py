import argparse
import os

from ament_index_python.packages import get_package_share_directory
from perro.gait_player import (
    _format_front_row,
    _load_front_sequence,
    _rebase_tick_frames,
    _stance_ticks,
)
import yaml


def main(args=None):
    package_config = os.path.join(get_package_share_directory('perro'), 'config')
    parser = argparse.ArgumentParser(
        description='Write the gait as front.txt-format Dynamixel sync-write '
        'rows for the physical robot, centred on the hardware neutral pose '
        '(hardware_home_ticks, same as Perro/stance.txt).'
    )
    parser.add_argument('output', help='Path of the sequence file to write.')
    parser.add_argument(
        '--sequence', default=os.path.join(package_config, 'front.txt')
    )
    parser.add_argument(
        '--servo-map', default=os.path.join(package_config, 'servo_map.yaml')
    )
    parser.add_argument('--step-scale', type=float, default=0.5)
    # The simulation stands on a taller stance (gait_player
    # stance_*_ticks) to compensate for the Gazebo model; the real robot walks
    # around its neutral pose, so no stance offset is applied by default.
    parser.add_argument('--stance-hip-pitch-ticks', type=int, default=0)
    parser.add_argument('--stance-knee-ticks', type=int, default=0)
    options = parser.parse_args(args)

    with open(options.servo_map, encoding='utf-8') as servo_file:
        hardware_home_ticks = yaml.safe_load(servo_file)['hardware_home_ticks']
    stance = _stance_ticks(
        hardware_home_ticks,
        options.stance_hip_pitch_ticks,
        options.stance_knee_ticks,
    )
    frames = _rebase_tick_frames(
        _load_front_sequence(options.sequence), stance, options.step_scale
    )
    with open(options.output, 'w', encoding='utf-8') as output_file:
        for frame in frames:
            output_file.write(_format_front_row(frame) + '\n')
    print(f'Wrote {len(frames)} frames to {options.output}')
    print(f'Walk centred on: {stance}')
