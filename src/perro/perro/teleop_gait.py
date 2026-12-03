"""
Drive the Perro motions in Gazebo from /cmd_vel (e.g. teleop_twist_keyboard).

The dominant component of the Twist picks the motion:
  linear.x  > 0 forward,    < 0 backward
  linear.y  > 0 left,       < 0 right
  angular.z > 0 turn_left,  < 0 turn_right
A zero Twist stops the robot in the neutral stance. Every change eases from
the pose being commanded to the first row of the new motion (or to neutral),
then the motion loops until the command changes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from perro.gait_player import (
    _blend,
    _interpolate_frames,
    _load_front_sequence,
    _rebase_tick_frames,
    _simulation_frames_from_ticks,
    GaitPlayer,
    HOME_HIP_PITCH_OFFSETS,
    HOME_KNEE_OFFSETS,
    JOINT_NAMES,
    MOTION_FILES,
    PUBLISH_PERIOD,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray, String, UInt16MultiArray
import yaml


def motion_for(twist, deadband):
    """Return the motion name for a Twist, or None to stand still."""
    components = (
        (twist.linear.x, 'forward', 'backward'),
        (twist.linear.y, 'left', 'right'),
        (twist.angular.z, 'turn_left', 'turn_right'),
    )
    value, positive, negative = max(components, key=lambda c: abs(c[0]))
    if abs(value) <= deadband:
        return None
    return positive if value > 0 else negative


class TeleopGait(Node):
    def __init__(self):
        super().__init__(
            'perro_teleop_gait',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        package_share = get_package_share_directory('perro')
        config = os.path.join(package_share, 'config')
        self.declare_parameter('cycle_period', 1.0)
        self.declare_parameter('ease_seconds', 0.5)
        self.declare_parameter('deadband', 0.01)
        # Stop if no /cmd_vel arrives for this long; 0 disables (the default,
        # because teleop_twist_keyboard only publishes when a key is pressed).
        self.declare_parameter('cmd_timeout', 0.0)
        self._cycle_period = float(self.get_parameter('cycle_period').value)
        self._ease_seconds = float(self.get_parameter('ease_seconds').value)
        self._deadband = float(self.get_parameter('deadband').value)
        self._cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        if self._cycle_period <= 0.0 or self._ease_seconds <= 0.0:
            raise ValueError('cycle_period and ease_seconds must be positive.')

        with open(os.path.join(config, 'servo_map.yaml'), encoding='utf-8') as f:
            servo_map = yaml.safe_load(f)
        entries = sorted(servo_map['joints'].items(), key=lambda e: e[1]['id'])
        if tuple(name for name, _ in entries) != JOINT_NAMES:
            raise ValueError('Servo map joint order does not match the robot model.')
        neutral_ticks = servo_map['hardware_home_ticks']
        calibration = [
            {'direction': entry['direction'],
             'radians_per_unit': servo_map['rad_per_unit']}
            for _, entry in entries
        ]
        home_positions = [
            entry['default_rad']
            + HOME_HIP_PITCH_OFFSETS.get(name, 0.0)
            + HOME_KNEE_OFFSETS.get(name, 0.0)
            for name, entry in entries
        ]
        limits = GaitPlayer._read_joint_limits(
            os.path.join(package_share, 'urdf', 'perro.urdf.xacro')
        )
        # Same playback as gait_player motion:=<m>: files are already scaled
        # and centred on neutral, so rebasing on neutral leaves them unchanged.
        self._ticks = {}
        self._frames = {}
        for motion, file_name in MOTION_FILES.items():
            ticks = _rebase_tick_frames(
                _load_front_sequence(os.path.join(config, file_name)),
                neutral_ticks,
            )
            self._ticks[motion] = ticks
            self._frames[motion] = _simulation_frames_from_ticks(
                ticks, neutral_ticks, home_positions, calibration, limits
            )
        self._neutral_ticks = list(neutral_ticks)
        self._neutral = _simulation_frames_from_ticks(
            [neutral_ticks], neutral_ticks, home_positions, calibration, limits
        )[0]

        self._requested = None
        self._last_cmd_time = None
        self._motion = None           # motion being played (None = stance)
        self._ease = None             # (start time, from pose, from ticks)
        self._walk_start = None
        self._positions = list(self._neutral)
        self._hardware_ticks = list(self._neutral_ticks)
        self._last_status = None

        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self._publisher = self.create_publisher(
            Float64MultiArray, '/forward_position_controller/commands', 10
        )
        self._tick_publisher = self.create_publisher(
            UInt16MultiArray, '/perro/hardware_ticks', 10
        )
        self._status_publisher = self.create_publisher(
            String, '/perro/teleop_status', 10
        )
        self.create_timer(PUBLISH_PERIOD, self._step)
        self.get_logger().info(
            'Ready. Run teleop_twist_keyboard: i/, forward/back, '
            'J/L (Shift) sideways, j/l turn, k stop.'
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd_vel(self, twist):
        self._requested = motion_for(twist, self._deadband)
        self._last_cmd_time = self._now()

    def _target_start(self, motion):
        if motion is None:
            return self._neutral, self._neutral_ticks
        return self._frames[motion][0], self._ticks[motion][0]

    def _step(self):
        now = self._now()
        requested = self._requested
        if (self._cmd_timeout > 0.0 and self._last_cmd_time is not None
                and now - self._last_cmd_time > self._cmd_timeout):
            requested = None
        if requested != self._motion:
            # Ease from wherever we are now into the new motion's first row.
            self._motion = requested
            self._ease = (now, list(self._positions), list(self._hardware_ticks))
            self.get_logger().info(f'Motion: {requested or "stop (neutral)"}')

        if self._ease is not None:
            started, from_pose, from_ticks = self._ease
            alpha = min(1.0, (now - started) / self._ease_seconds)
            target_pose, target_ticks = self._target_start(self._motion)
            positions = _blend(from_pose, target_pose, alpha)
            ticks = [round(t) for t in _blend(from_ticks, target_ticks, alpha)]
            status = f'easing to {self._motion or "neutral"}'
            if alpha >= 1.0:
                self._ease = None
                self._walk_start = now
        elif self._motion is None:
            positions, ticks = self._neutral, self._neutral_ticks
            status = 'neutral'
        else:
            frames = self._frames[self._motion]
            phase = (now - self._walk_start) / self._cycle_period * len(frames)
            index, positions = _interpolate_frames(frames, phase)
            ticks = self._ticks[self._motion][index]
            status = self._motion

        self._positions = list(positions)
        self._hardware_ticks = list(ticks)
        message = Float64MultiArray()
        message.data = self._positions
        self._publisher.publish(message)
        tick_message = UInt16MultiArray()
        tick_message.data = self._hardware_ticks
        self._tick_publisher.publish(tick_message)
        if status != self._last_status:
            status_message = String()
            status_message.data = status
            self._status_publisher.publish(status_message)
            self._last_status = status


def main(args=None):
    rclpy.init(args=args)
    node = TeleopGait()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
