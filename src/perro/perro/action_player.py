"""
Play a Perro pose action (sit, tilt, bow, shake hands, ...) in Gazebo.

Action files are made by make_actions: rows of hardware ticks, one every
ROW_PERIOD (20 ms) at speed 1.0, starting and ending in the neutral pose.

  ros2 run perro action_player --ros-args -p action:=sit
"""

import datetime
import math
import os

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import numpy as np
from perro.gait_player import (
    _interpolate_frames,
    _load_front_sequence,
    _simulation_frames_from_ticks,
    GaitPlayer,
    HOME_HIP_PITCH_OFFSETS,
    HOME_KNEE_OFFSETS,
    HOME_SETTLE_SECONDS,
    PUBLISH_PERIOD,
)
from perro.pose_actions import ACTION_NAMES, ROW_PERIOD
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray, UInt16MultiArray
import yaml


def _roll_pitch_yaw(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class ActionPlayer(Node):
    def __init__(self):
        super().__init__(
            'perro_action_player',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        package_share = get_package_share_directory('perro')
        config = os.path.join(package_share, 'config')
        self.declare_parameter('action', 'sit')
        # An explicit sequence_path overrides action.
        self.declare_parameter('sequence_path', '')
        # 2.0 plays twice as fast, 0.5 half speed.
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('repeat', 1)
        self.declare_parameter('plot_dir', os.path.join(os.getcwd(), 'gait_plots'))
        action = self.get_parameter('action').value
        sequence_path = self.get_parameter('sequence_path').value
        if not sequence_path:
            if action not in ACTION_NAMES:
                raise ValueError(f'action must be one of {", ".join(ACTION_NAMES)}.')
            sequence_path = os.path.join(config, f'action_{action}.txt')
        speed = float(self.get_parameter('speed').value)
        self._repeat = int(self.get_parameter('repeat').value)
        if speed <= 0.0 or self._repeat < 1:
            raise ValueError('speed must be positive and repeat at least 1.')
        self._name = action if not self.get_parameter('sequence_path').value \
            else os.path.basename(sequence_path)
        self._plot_dir = self.get_parameter('plot_dir').value

        with open(os.path.join(config, 'servo_map.yaml'), encoding='utf-8') as f:
            servo_map = yaml.safe_load(f)
        entries = sorted(servo_map['joints'].items(), key=lambda e: e[1]['id'])
        neutral_ticks = servo_map['hardware_home_ticks']
        calibration = [
            {'direction': entry['direction'],
             'radians_per_unit': servo_map['rad_per_unit']}
            for _, entry in entries
        ]
        home_positions = [
            entry['default_rad'] + HOME_HIP_PITCH_OFFSETS.get(name, 0.0)
            + HOME_KNEE_OFFSETS.get(name, 0.0)
            for name, entry in entries
        ]
        limits = GaitPlayer._read_joint_limits(
            os.path.join(package_share, 'urdf', 'perro.urdf.xacro')
        )
        self._ticks = _load_front_sequence(sequence_path)
        self._neutral_ticks = list(neutral_ticks)
        self._neutral, *self._frames = _simulation_frames_from_ticks(
            [neutral_ticks] + self._ticks, neutral_ticks, home_positions,
            calibration, limits,
        )
        self._row_period = ROW_PERIOD / speed
        self._duration = (len(self._frames) - 1) * self._row_period
        self.get_logger().info(
            f'Playing {sequence_path}: {len(self._frames)} rows, '
            f'{self._duration:.1f} s x {self._repeat}'
        )

        self.finished = False
        self._start_time = None
        self._odom_log = []
        self.create_subscription(Odometry, '/model/perro/odometry', self._on_odom, 50)
        self._publisher = self.create_publisher(
            Float64MultiArray, '/forward_position_controller/commands', 10
        )
        self._tick_publisher = self.create_publisher(
            UInt16MultiArray, '/perro/hardware_ticks', 10
        )
        self.create_timer(PUBLISH_PERIOD, self._step)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, message):
        if self._start_time is None:
            return
        pose = message.pose.pose
        q = pose.orientation
        self._odom_log.append([self._now() - self._start_time,
                               pose.position.x, pose.position.y, pose.position.z,
                               *_roll_pitch_yaw(q.x, q.y, q.z, q.w)])

    def _step(self):
        now = self._now()
        if self._start_time is None:
            self._start_time = now
        elapsed = now - self._start_time - HOME_SETTLE_SECONDS
        if elapsed >= self._repeat * self._duration + HOME_SETTLE_SECONDS:
            self.finished = True
            return
        if elapsed < 0.0:
            positions, ticks = self._neutral, self._neutral_ticks
        elif elapsed >= self._repeat * self._duration:
            positions, ticks = self._frames[-1], self._ticks[-1]
        else:
            phase = (elapsed % self._duration) / self._row_period
            index, positions = _interpolate_frames(self._frames, phase)
            ticks = self._ticks[index]
        message = Float64MultiArray()
        message.data = list(positions)
        self._publisher.publish(message)
        tick_message = UInt16MultiArray()
        tick_message.data = list(ticks)
        self._tick_publisher.publish(tick_message)

    def save_report(self):
        """Print body roll/pitch/height extremes and plot them."""
        if len(self._odom_log) < 2:
            return
        log = np.array(self._odom_log)
        t, z = log[:, 0], log[:, 3]
        roll, pitch, yaw = (np.degrees(log[:, i]) for i in (4, 5, 6))
        start = log[0]
        moved = 100.0 * math.hypot(log[-1, 1] - start[1], log[-1, 2] - start[2])
        nose_up = -pitch
        print(f'{self._name}: nose-up {nose_up.min():.0f}..{nose_up.max():.0f} deg, '
              f'roll {roll.min():.0f}..{roll.max():.0f} deg, height '
              f'{100 * z.min():.1f}..{100 * z.max():.1f} cm; at the end moved '
              f'{moved:.1f} cm, yaw {yaw[-1] - yaw[0]:+.1f} deg, '
              f'roll {roll[-1]:+.1f}, nose-up {nose_up[-1]:+.1f}')
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        output_dir = os.path.join(
            self._plot_dir,
            f'{datetime.datetime.now():%Y%m%d_%H%M%S}_{self._name}',
        )
        os.makedirs(output_dir, exist_ok=True)
        figure, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        axes[0].plot(t, nose_up, label='nose-up')
        axes[0].plot(t, roll, label='roll (+ = right side down)')
        axes[0].set_ylabel('deg')
        axes[0].legend(fontsize=8)
        axes[1].plot(t, 100 * z, color='#6a3d9a')
        axes[1].set_ylabel('body height (cm)')
        axes[2].plot(t, 100 * (log[:, 1] - start[1]), label='x')
        axes[2].plot(t, 100 * (log[:, 2] - start[2]), label='y')
        axes[2].set_ylabel('drift (cm)')
        axes[2].legend(fontsize=8)
        axes[2].set_xlabel('sim time from start (s); action starts at '
                           f'{HOME_SETTLE_SECONDS:.0f} s')
        for axis in axes:
            axis.grid(alpha=0.3)
        axes[0].set_title(f'Perro action: {self._name}')
        figure.tight_layout()
        figure.savefig(os.path.join(output_dir, 'body.png'), dpi=110)
        plt.close(figure)
        np.save(os.path.join(output_dir, 'body.npy'), log)
        print(f'Plot written to {output_dir}/body.png')


def main(args=None):
    rclpy.init(args=args)
    node = ActionPlayer()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save_report()
        node.destroy_node()
        rclpy.try_shutdown()
