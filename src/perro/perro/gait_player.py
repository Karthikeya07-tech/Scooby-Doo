import csv
import datetime
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String, UInt16MultiArray
import yaml


# Commands are interpolated between front.txt keyframes at this rate.
PUBLISH_PERIOD = 0.01
# Seconds of sim time for one full pass through front.txt. Keyframes are
# spread evenly over the cycle (49 keyframes -> ~20 ms each at 1 s).
DEFAULT_CYCLE_PERIOD = 1.0
# By default the simulation plays the same file as the physical robot
# (hardware_test/perro_hw.py run): front_corrected.txt, already scaled and
# centred on the hardware neutral pose, so no extra scaling or stance offset.
DEFAULT_SEQUENCE_FILE = 'front_corrected.txt'
# motion parameter -> sequence file in config/ (all exported with
# export_gait --step-scale 0.8, centred on the hardware neutral pose).
MOTION_FILES = {
    'forward': DEFAULT_SEQUENCE_FILE,
    'backward': 'back_corrected.txt',
    'left': 'l_left_corrected.txt',
    'right': 'l_right_corrected.txt',
    'turn_left': 't_left_corrected.txt',
    'turn_right': 't_right_corrected.txt',
}
# Fraction of the sequence's joint motion that is played back.
DEFAULT_STEP_SCALE = 1.0
# Optional stance offset from hardware neutral, in ticks; mirrored legs
# (FR, RL) take the opposite sign. 34/65 gives the taller "new" stance (feet
# under the hips, hips ~14.5 cm up instead of ~11.8 cm). Keep the URDF
# initial_value entries in sync with these defaults.
DEFAULT_STANCE_HIP_PITCH_TICKS = 0
DEFAULT_STANCE_KNEE_TICKS = 0
STANCE_LEG_SIGNS = {'FL': 1, 'FR': -1, 'RR': 1, 'RL': -1}
HOME_SETTLE_SECONDS = 2.0
# The gait does not start at the stance pose. start_mode 'ease' (default, as
# perro_hw.py run does on hardware) moves from the stance to the first frame
# over this time with the gait paused, then starts the gait at frame 0;
# 'fade' instead blends the stance into the already-running gait.
GAIT_BLEND_SECONDS = 1.0
HOME_HIP_PITCH_OFFSETS = {
    'FL_hip_pitch': math.pi,
    'FR_hip_pitch': -math.pi,
    'RR_hip_pitch': math.pi,
    'RL_hip_pitch': -math.pi,
}
HOME_KNEE_OFFSETS = {
    'FL_knee': -math.pi / 2.0,
    'FR_knee': math.pi / 2.0,
    'RR_knee': -math.pi / 2.0,
    'RL_knee': math.pi / 2.0,
}
JOINT_NAMES = (
    'FL_hip_roll',
    'FL_hip_pitch',
    'FL_knee',
    'FR_hip_roll',
    'FR_hip_pitch',
    'FR_knee',
    'RR_hip_roll',
    'RR_hip_pitch',
    'RR_knee',
    'RL_hip_roll',
    'RL_hip_pitch',
    'RL_knee',
)


FRONT_WRAPPER_HEADER = (0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6)
FRONT_PACKET_HEADER = (255, 255, 254, 40, 131, 30, 2)


def _load_front_sequence(sequence_path):
    frames = []
    with open(sequence_path, encoding='utf-8', newline='') as sequence_file:
        for line_number, row in enumerate(csv.reader(sequence_file), start=1):
            try:
                values = [int(value) for value in row]
            except ValueError as error:
                raise ValueError(
                    f'front.txt line {line_number} contains a non-integer value.'
                ) from error
            if len(values) != 61 or tuple(values[:17]) != FRONT_WRAPPER_HEADER:
                raise ValueError(
                    f'front.txt line {line_number} has an invalid packet wrapper.'
                )
            packet = values[17:]
            if tuple(packet[:7]) != FRONT_PACKET_HEADER:
                raise ValueError(
                    f'front.txt line {line_number} has an invalid servo packet.'
                )
            checksum = 255 - (sum(packet[2:-1]) & 255)
            if packet[-1] != checksum:
                raise ValueError(
                    f'front.txt line {line_number} has an invalid checksum.'
                )

            frame = [None] * len(JOINT_NAMES)
            for index in range(len(JOINT_NAMES)):
                servo_id, low, high = packet[7 + index * 3:10 + index * 3]
                if servo_id not in range(1, len(JOINT_NAMES) + 1):
                    raise ValueError(
                        f'front.txt line {line_number} has invalid servo ID '
                        f'{servo_id}.'
                    )
                if frame[servo_id - 1] is not None:
                    raise ValueError(
                        f'front.txt line {line_number} repeats servo ID {servo_id}.'
                    )
                if not 0 <= low <= 255 or not 0 <= high <= 255:
                    raise ValueError(
                        f'front.txt line {line_number} has invalid tick bytes.'
                    )
                tick = low + (high << 8)
                if tick > 1023:
                    raise ValueError(
                        f'front.txt line {line_number} has servo ID {servo_id} '
                        f'tick {tick} outside the range 0..1023.'
                    )
                frame[servo_id - 1] = tick
            if any(tick is None for tick in frame):
                raise ValueError(
                    f'front.txt line {line_number} is missing a servo ID.'
                )
            frames.append(frame)

    if not frames:
        raise ValueError('front.txt contains no gait frames.')
    return frames


def _format_front_row(ticks):
    packet = list(FRONT_PACKET_HEADER)
    for index, tick in enumerate(ticks):
        packet += [index + 1, tick & 255, tick >> 8]
    packet.append(255 - (sum(packet[2:]) & 255))
    return ','.join(str(value) for value in FRONT_WRAPPER_HEADER + tuple(packet))


def _stance_ticks(hardware_home_ticks, hip_pitch_ticks, knee_ticks):
    stance = list(hardware_home_ticks)
    for index, name in enumerate(JOINT_NAMES):
        sign = STANCE_LEG_SIGNS[name[:2]]
        if name.endswith('_hip_pitch'):
            stance[index] += sign * hip_pitch_ticks
        elif name.endswith('_knee'):
            stance[index] += sign * knee_ticks
    return stance


def _rebase_tick_frames(frames, base_ticks, step_scale=1.0):
    # Centre each joint's motion on its cycle mean, not on frames[0]: the first
    # front.txt frame is mid-stride, so anchoring it to the stance shifts every
    # leg by a different amount and the robot walks in a curve.
    mean_ticks = [sum(column) / len(frames) for column in zip(*frames)]
    rebased_frames = [
        [
            base_ticks[index] + round(step_scale * (tick - mean_ticks[index]))
            for index, tick in enumerate(frame)
        ]
        for frame in frames
    ]
    for frame_index, frame in enumerate(rebased_frames, start=1):
        invalid = [
            f'Servo ID {index + 1} target tick {tick}'
            for index, tick in enumerate(frame)
            if not 0 <= tick <= 1023
        ]
        if invalid:
            raise ValueError(
                f'front.txt frame {frame_index} exceeds the hardware tick range: '
                + ', '.join(invalid)
            )
    return rebased_frames


def _simulation_frames_from_ticks(
    tick_frames,
    hardware_home_ticks,
    home_positions,
    joint_calibration,
    joint_limits,
):
    frames = []
    for tick_frame in tick_frames:
        positions = []
        for index, name in enumerate(JOINT_NAMES):
            calibration = joint_calibration[index]
            position = home_positions[index] + (
                calibration['direction']
                * (tick_frame[index] - hardware_home_ticks[index])
                * calibration['radians_per_unit']
            )
            lower, upper = joint_limits[name]
            positions.append(max(lower, min(upper, position)))
        frames.append(positions)
    return frames


def _blend(start, end, alpha):
    return [a + alpha * (b - a) for a, b in zip(start, end)]


def _interpolate_frames(frames, phase):
    index = int(math.floor(phase)) % len(frames)
    alpha = phase - math.floor(phase)
    start = frames[index]
    end = frames[(index + 1) % len(frames)]
    return index, _blend(start, end, alpha)


class GaitPlayer(Node):
    def __init__(self):
        # Time the gait against Gazebo's clock, which can run well below
        # real time; wall-clock timing makes the gait too fast to track.
        super().__init__(
            'perro_gait_player',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        package_share = get_package_share_directory('perro')
        self.declare_parameter(
            'model_path',
            os.path.join(package_share, 'urdf', 'perro.urdf.xacro'),
        )
        self.declare_parameter(
            'servo_map_path',
            os.path.join(package_share, 'config', 'servo_map.yaml'),
        )
        self.declare_parameter('motion', 'forward')
        # An explicit sequence_path overrides motion.
        self.declare_parameter('sequence_path', '')
        self.declare_parameter('cycle_period', DEFAULT_CYCLE_PERIOD)
        self.declare_parameter('step_scale', DEFAULT_STEP_SCALE)
        self.declare_parameter(
            'stance_hip_pitch_ticks', DEFAULT_STANCE_HIP_PITCH_TICKS
        )
        self.declare_parameter('stance_knee_ticks', DEFAULT_STANCE_KNEE_TICKS)
        # cycles > 0 stops after that many walk cycles; 0 walks until Ctrl+C.
        self.declare_parameter('cycles', 0)
        self.declare_parameter('start_mode', 'ease')
        # Recorded runs are plotted into plot_dir/<timestamp>/ on exit.
        self.declare_parameter('record', True)
        self.declare_parameter('plot_dir', os.path.join(os.getcwd(), 'gait_plots'))
        model_path = self.get_parameter('model_path').value
        servo_map_path = self.get_parameter('servo_map_path').value
        sequence_path = self.get_parameter('sequence_path').value
        if not sequence_path:
            motion = self.get_parameter('motion').value
            if motion not in MOTION_FILES:
                raise ValueError(
                    f'motion must be one of {", ".join(MOTION_FILES)}.'
                )
            sequence_path = os.path.join(
                package_share, 'config', MOTION_FILES[motion]
            )
        self.get_logger().info(f'Playing {sequence_path}')

        with open(servo_map_path, encoding='utf-8') as servo_file:
            servo_map = yaml.safe_load(servo_file)
        joint_entries = sorted(
            servo_map['joints'].items(), key=lambda entry: entry[1]['id']
        )
        if tuple(name for name, _ in joint_entries) != JOINT_NAMES:
            raise ValueError('Servo map joint order does not match the robot model.')
        hardware_home_ticks = servo_map['hardware_home_ticks']
        if len(hardware_home_ticks) != len(JOINT_NAMES):
            raise ValueError(
                'hardware_home_ticks must contain one tick for each servo ID.'
            )
        if any(not 0 <= tick <= 1023 for tick in hardware_home_ticks):
            raise ValueError('Hardware home ticks must be in the range 0..1023.')

        self._joint_calibration = [
            {
                'direction': entry['direction'],
                'default_raw': entry['default_raw'],
                'default_rad': entry['default_rad'],
                'center': servo_map['center'],
                'radians_per_unit': servo_map['rad_per_unit'],
            }
            for _, entry in joint_entries
        ]
        self._home_positions = [
            entry['default_rad']
            + HOME_HIP_PITCH_OFFSETS.get(name, 0.0)
            + HOME_KNEE_OFFSETS.get(name, 0.0)
            for name, entry in joint_entries
        ]
        self._joint_limits = self._read_joint_limits(model_path)
        source_frames = _load_front_sequence(sequence_path)
        step_scale = float(self.get_parameter('step_scale').value)
        if step_scale <= 0.0:
            raise ValueError('step_scale must be positive.')
        self._stance_ticks = _stance_ticks(
            hardware_home_ticks,
            int(self.get_parameter('stance_hip_pitch_ticks').value),
            int(self.get_parameter('stance_knee_ticks').value),
        )
        self._hardware_frames = _rebase_tick_frames(
            source_frames, self._stance_ticks, step_scale
        )
        self._stance_positions, *self._frames = _simulation_frames_from_ticks(
            [self._stance_ticks] + self._hardware_frames,
            hardware_home_ticks,
            self._home_positions,
            self._joint_calibration,
            self._joint_limits,
        )
        cycle_period = float(self.get_parameter('cycle_period').value)
        if cycle_period <= 0.0:
            raise ValueError('cycle_period must be positive.')
        self._frame_period = cycle_period / len(self._frames)
        self._cycle_period = cycle_period
        self._cycles = int(self.get_parameter('cycles').value)
        self._start_mode = self.get_parameter('start_mode').value
        if self._start_mode not in ('ease', 'fade'):
            raise ValueError("start_mode must be 'ease' or 'fade'.")
        # Sim time from start until the gait phase begins advancing.
        self._gait_offset = HOME_SETTLE_SECONDS + (
            GAIT_BLEND_SECONDS if self._start_mode == 'ease' else 0.0
        )
        self.finished = False
        self._model_path = model_path
        self._record = bool(self.get_parameter('record').value)
        self._plot_dir = self.get_parameter('plot_dir').value
        self._cmd_log = []
        self._joint_log = []
        self._odom_log = []
        if self._record:
            self.create_subscription(
                JointState, '/joint_states', self._on_joint_state, 50
            )
            self.create_subscription(
                Odometry, '/model/perro/odometry', self._on_odometry, 50
            )
        self._start_time = None
        self._last_hardware_status = None
        self._publisher = self.create_publisher(
            Float64MultiArray, '/forward_position_controller/commands', 10
        )
        self._hardware_tick_publisher = self.create_publisher(
            UInt16MultiArray, '/perro/hardware_ticks', 10
        )
        self._hardware_status_publisher = self.create_publisher(
            String, '/perro/hardware_tick_status', 10
        )
        self.create_timer(PUBLISH_PERIOD, self._publish_positions)

    @staticmethod
    def _read_joint_limits(model_path):
        model = ET.parse(model_path).getroot()
        limits = {}
        for joint in model.findall('joint'):
            limit = joint.find('limit')
            if joint.get('type') == 'revolute' and limit is not None:
                limits[joint.get('name')] = (
                    float(limit.get('lower')),
                    float(limit.get('upper')),
                )
        missing = set(JOINT_NAMES) - limits.keys()
        if missing:
            raise ValueError(f'URDF is missing limits for joints: {sorted(missing)}')
        return limits

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint_state(self, message):
        if self._start_time is None:
            return
        positions = dict(zip(message.name, message.position))
        if all(name in positions for name in JOINT_NAMES):
            self._joint_log.append(
                [self._now()] + [positions[name] for name in JOINT_NAMES]
            )

    def _on_odometry(self, message):
        if self._start_time is None:
            return
        pose = message.pose.pose
        self._odom_log.append([
            self._now(),
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        ])

    def save_report(self):
        """Plot the recorded run; returns the output directory or None."""
        if not self._record or len(self._cmd_log) < 2:
            return None
        from perro.gait_plots import save_plots
        from perro.kinematics import LegKinematics

        def columns(log, width):
            return np.array(log, dtype=float).reshape(-1, width)

        commanded = columns(self._cmd_log, 13)
        joints = columns(self._joint_log, 13)
        odometry = columns(self._odom_log, 8)
        start = self._start_time
        end = commanded[-1, 0]
        gait_start = start + self._gait_offset
        blend_start = start + HOME_SETTLE_SECONDS
        record = {
            'cmd_t': commanded[:, 0], 'cmd_q': commanded[:, 1:],
            'js_t': joints[:, 0], 'js_q': joints[:, 1:],
            'odom_t': odometry[:, 0], 'odom_p': odometry[:, 1:4],
            'odom_q': odometry[:, 4:8],
            'timeline': {
                'hold_start': start,
                'blend_start': blend_start,
                'blend_end': blend_start + GAIT_BLEND_SECONDS,
                'blend_label': ('ease to row 1' if self._start_mode == 'ease'
                                else 'fade-in'),
                'cycle_starts': list(np.arange(gait_start, end, self._cycle_period)),
            },
        }
        output_dir = os.path.join(
            self._plot_dir, datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        )
        written, summary = save_plots(
            record, JOINT_NAMES, LegKinematics(self._model_path), output_dir
        )
        print(f'Gait plots written to {output_dir}: {", ".join(written)}')
        print('\n'.join(summary))
        return output_dir

    def _publish_positions(self):
        now = self._now()
        if self._start_time is None:
            self._start_time = now
        gait_time = now - self._start_time - self._gait_offset
        ease_time = now - self._start_time - HOME_SETTLE_SECONDS
        if self._cycles > 0 and gait_time >= self._cycles * self._cycle_period:
            self.finished = True
            return
        if self._start_mode == 'ease' and 0.0 <= ease_time < GAIT_BLEND_SECONDS:
            alpha = ease_time / GAIT_BLEND_SECONDS
            positions = _blend(self._stance_positions, self._frames[0], alpha)
            hardware_ticks = [
                round(tick) for tick in
                _blend(self._stance_ticks, self._hardware_frames[0], alpha)
            ]
            hardware_status = 'VALID ease to first frame'
        elif gait_time >= 0.0:
            frame_index, positions = _interpolate_frames(
                self._frames, gait_time / self._frame_period
            )
            hardware_ticks = self._hardware_frames[frame_index]
            blend = min(1.0, gait_time / GAIT_BLEND_SECONDS)
            if self._start_mode == 'fade' and blend < 1.0:
                positions = _blend(self._stance_positions, positions, blend)
                hardware_ticks = [
                    round(tick)
                    for tick in _blend(self._stance_ticks, hardware_ticks, blend)
                ]
            hardware_status = 'VALID gait frame'
        else:
            positions = self._stance_positions
            hardware_ticks = self._stance_ticks
            hardware_status = 'VALID home pose'

        message = Float64MultiArray()
        message.data = positions
        self._publisher.publish(message)
        if self._record:
            self._cmd_log.append([now] + list(positions))
        tick_message = UInt16MultiArray()
        tick_message.data = hardware_ticks
        self._hardware_tick_publisher.publish(tick_message)
        if hardware_status != self._last_hardware_status:
            status_message = String()
            status_message.data = hardware_status
            self._hardware_status_publisher.publish(status_message)
            self._last_hardware_status = hardware_status


def main(args=None):
    rclpy.init(args=args)
    node = GaitPlayer()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save_report()
        node.destroy_node()
        rclpy.try_shutdown()
