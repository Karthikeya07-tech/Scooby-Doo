#!/usr/bin/env python3
"""Connection check and gait test for the physical Perro robot over a U2D2 or USB2AX.

Commands:
  check   Find the adapter, ping servos 1-12 and report their state. No motion.
  stance  Ease all servos to the old (neutral) or new (taller) stance, hold.
  play    Ease to the stance, play the walking sequence, ease back, hold.
  run     Ease to neutral (hardware_home_ticks), hold 2 s, ease to row 1,
          then send the file's rows as-is, evenly spread
          over --cycle-period seconds (default 1.0, as in simulation).
  relax   Turn torque off on all servos (the robot will sag or fall).

The walking sequence is a front.txt-format file (default
src/perro/config/front_corrected.txt). The stance is the per-servo cycle mean
of that sequence, which is how gait_player builds it.
"""

import argparse
import math
import os
import sys
import time

import serial.tools.list_ports
import yaml

try:
    import dynamixel_sdk as dxl
except ImportError:
    sys.path.append('/opt/ros/jazzy/lib/python3.12/site-packages')
    import dynamixel_sdk as dxl


WORKSPACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_SEQUENCE = os.path.join(
    WORKSPACE, 'src', 'perro', 'config', 'front_corrected.txt'
)
# --motion -> sequence file in src/perro/config (same as gait_player motion).
MOTION_FILES = {
    'forward': 'front_corrected.txt',
    'backward': 'back_corrected.txt',
    'left': 'l_left_corrected.txt',
    'right': 'l_right_corrected.txt',
    'turn_left': 't_left_corrected.txt',
    'turn_right': 't_right_corrected.txt',
}
DEFAULT_SERVO_MAP = os.path.join(
    WORKSPACE, 'src', 'perro', 'config', 'servo_map.yaml'
)
# Seconds to hold the neutral (hardware home) pose before walking, as the
# simulation does.
NEUTRAL_HOLD_SECONDS = 2.0
# The "new" stance is the taller pose from the simulation: neutral plus these
# offsets on hip pitch and knee, opposite sign on the mirrored FR/RL legs
# (same as gait_player DEFAULT_STANCE_*_TICKS).
NEW_STANCE_HIP_PITCH_TICKS = 34
NEW_STANCE_KNEE_TICKS = 65
# run --speed presets: seconds per pass through the sequence file.
SPEED_CYCLE_PERIODS = {'slow': 2.0, 'normal': 1.0, 'fast': 0.6}
SERVO_IDS = list(range(1, 13))
JOINT_NAMES = (
    'FL_hip_roll', 'FL_hip_pitch', 'FL_knee',
    'FR_hip_roll', 'FR_hip_pitch', 'FR_knee',
    'RR_hip_roll', 'RR_hip_pitch', 'RR_knee',
    'RL_hip_roll', 'RL_hip_pitch', 'RL_knee',
)
ADAPTER_USB_IDS = {
    (0x0403, 0x6014): 'U2D2',
    (0x16D0, 0x06A7): 'USB2AX',
}
# Host-side rates dynamixel_sdk accepts. A USB2AX ignores the host rate (it
# runs the bus at its own rate); on a U2D2, the nearest rate is close enough,
# e.g. 57600 is within 0.8% of the AX-12A's 57142.
SDK_BAUD_RATES = (
    9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 576000,
    921600, 1000000, 1152000, 2000000, 2500000, 3000000, 3500000, 4000000,
)
AX_BAUD_RATES = (57142, 115200, 200000, 250000, 400000, 500000)

# AX-12A control table (protocol 1.0).
AX12A_MODEL_NUMBER = 12
ADDR_MODEL_NUMBER = 0
ADDR_TORQUE_ENABLE = 24
ADDR_GOAL_POSITION = 30
ADDR_MOVING_SPEED = 32
ADDR_PRESENT_POSITION = 36
ADDR_PRESENT_VOLTAGE = 42
ADDR_PRESENT_TEMPERATURE = 43
ADDR_STATUS_RETURN_LEVEL = 16

# AX-12A no-load speed is 59 rpm at 12 V = ~1200 ticks/s.
AX12A_MAX_TICKS_PER_SECOND = 1200
EASE_TICKS_PER_SECOND = 100
MIN_VOLTAGE = 9.0
MAX_TEMPERATURE = 65
ERROR_BITS = (
    'input voltage', 'angle limit', 'overheating', 'range',
    'checksum', 'overload', 'instruction',
)

WRAPPER_HEADER = (0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6)
PACKET_HEADER = (255, 255, 254, 40, 131, 30, 2)


class PerroError(RuntimeError):
    pass


def load_neutral(path):
    with open(path, encoding='utf-8') as servo_file:
        neutral = yaml.safe_load(servo_file)['hardware_home_ticks']
    if len(neutral) != len(SERVO_IDS) or not all(
        0 <= tick <= 1023 for tick in neutral
    ):
        raise PerroError(f'{path}: invalid hardware_home_ticks.')
    return neutral


def load_sequence(path):
    frames = []
    with open(path, encoding='utf-8') as sequence_file:
        for line_number, line in enumerate(sequence_file, start=1):
            if not line.strip():
                continue
            values = [int(value) for value in line.split(',')]
            packet = values[17:]
            if (
                len(values) != 61
                or tuple(values[:17]) != WRAPPER_HEADER
                or tuple(packet[:7]) != PACKET_HEADER
            ):
                raise PerroError(f'{path}:{line_number}: invalid packet layout.')
            if packet[-1] != 255 - (sum(packet[2:-1]) & 255):
                raise PerroError(f'{path}:{line_number}: invalid checksum.')
            ticks = {}
            for index in range(12):
                servo_id, low, high = packet[7 + index * 3:10 + index * 3]
                ticks[servo_id] = low + (high << 8)
            if sorted(ticks) != SERVO_IDS or not all(
                0 <= tick <= 1023 for tick in ticks.values()
            ):
                raise PerroError(f'{path}:{line_number}: invalid IDs or ticks.')
            frames.append([ticks[servo_id] for servo_id in SERVO_IDS])
    if not frames:
        raise PerroError(f'{path} contains no frames.')
    return frames


def find_port(requested):
    if requested:
        return requested
    ports = list(serial.tools.list_ports.comports())
    for port in ports:
        adapter = ADAPTER_USB_IDS.get((port.vid, port.pid))
        if adapter:
            print(f'Adapter: {adapter}')
            return port.device
    usb_ports = [port.device for port in ports if port.vid is not None]
    if len(usb_ports) == 1:
        return usb_ports[0]
    raise PerroError(
        'No U2D2 or USB2AX found. Check that it is plugged in (lsusb should '
        'list 0403:6014 Future Technology Devices or 16d0:06a7 USB2AX).'
        + (f' Other serial ports: {usb_ports}; pass one with --port.'
           if usb_ports else '')
    )


def describe_error(error_byte):
    return ', '.join(
        name for bit, name in enumerate(ERROR_BITS) if error_byte & (1 << bit)
    )


class Bus:
    def __init__(self, port_name, baud):
        self.port_name = port_name
        self.port = dxl.PortHandler(port_name)
        self.packet = dxl.PacketHandler(1.0)
        if not self.port.openPort():
            raise PerroError(
                f'Cannot open {port_name}. If permission is denied, make sure '
                'your user is in the dialout group and log in again.'
            )
        host_baud = min(SDK_BAUD_RATES, key=lambda rate: abs(rate - baud))
        if abs(host_baud - baud) > 0.02 * baud:
            raise PerroError(f'Baud rate {baud} is not supported by dynamixel_sdk.')
        if not self.port.setBaudRate(host_baud):
            raise PerroError(f'Cannot set baud rate {host_baud} on {port_name}.')
        self.baud = baud
        self._status_return_levels = {}
        self.sync_goal = dxl.GroupSyncWrite(
            self.port, self.packet, ADDR_GOAL_POSITION, 2
        )

    def close(self):
        self.port.closePort()

    def ping(self, servo_id):
        model, result, error = self.packet.ping(self.port, servo_id)
        return model if result == dxl.COMM_SUCCESS else None, error

    def read1(self, servo_id, address):
        value, result, error = self.packet.read1ByteTxRx(
            self.port, servo_id, address
        )
        self._check(result, error, servo_id, f'read address {address}')
        return value

    def read2(self, servo_id, address):
        value, result, error = self.packet.read2ByteTxRx(
            self.port, servo_id, address
        )
        self._check(result, error, servo_id, f'read address {address}')
        return value

    def write1(self, servo_id, address, value):
        if self._write_replies(servo_id):
            result, error = self.packet.write1ByteTxRx(
                self.port, servo_id, address, value
            )
        else:
            result = self.packet.write1ByteTxOnly(
                self.port, servo_id, address, value
            )
            error = 0
        self._check(result, error, servo_id, f'write address {address}')

    def write2(self, servo_id, address, value):
        if self._write_replies(servo_id):
            result, error = self.packet.write2ByteTxRx(
                self.port, servo_id, address, value
            )
        else:
            result = self.packet.write2ByteTxOnly(
                self.port, servo_id, address, value
            )
            error = 0
        self._check(result, error, servo_id, f'write address {address}')

    def _write_replies(self, servo_id):
        # Status return level 2 replies to every instruction; 0 or 1 never
        # reply to writes, so waiting for a status packet would time out.
        if servo_id not in self._status_return_levels:
            self._status_return_levels[servo_id] = self.read1(
                servo_id, ADDR_STATUS_RETURN_LEVEL
            )
        return self._status_return_levels[servo_id] >= 2

    def present_positions(self):
        return [
            self.read2(servo_id, ADDR_PRESENT_POSITION) for servo_id in SERVO_IDS
        ]

    def send_goals(self, ticks):
        self.sync_goal.clearParam()
        for servo_id, tick in zip(SERVO_IDS, ticks):
            self.sync_goal.addParam(servo_id, [tick & 255, tick >> 8])
        result = self.sync_goal.txPacket()
        if result != dxl.COMM_SUCCESS:
            raise PerroError(
                f'Sync write failed: {self.packet.getTxRxResult(result)}'
            )

    def _check(self, result, error, servo_id, action):
        if result != dxl.COMM_SUCCESS:
            raise PerroError(
                f'Servo {servo_id}: {action} failed: '
                f'{self.packet.getTxRxResult(result)}'
            )
        if error:
            raise PerroError(
                f'Servo {servo_id} reports error: {describe_error(error)}'
            )


def check_latency_timer(port_name):
    path = (
        f'/sys/bus/usb-serial/devices/{os.path.basename(port_name)}'
        '/latency_timer'
    )
    try:
        with open(path) as latency_file:
            latency = int(latency_file.read())
    except (OSError, ValueError):
        return
    if latency > 1:
        print(
            f'  Note: USB latency timer is {latency} ms (1 ms recommended for '
            f'faster reads):\n    echo 1 | sudo tee {path}'
        )


def open_bus(options):
    port_name = find_port(options.port)
    print(f'Port: {port_name}')
    check_latency_timer(port_name)
    bauds = AX_BAUD_RATES if options.scan_baud else (options.baud,)
    for baud in bauds:
        bus = Bus(port_name, baud)
        if any(bus.ping(servo_id)[0] is not None for servo_id in SERVO_IDS):
            print(f'Baud rate: {baud}')
            return bus
        bus.close()
    raise PerroError(
        f'Port {port_name} opened, but no servo answered at '
        f'{", ".join(map(str, bauds))} baud. Check robot power (AX-12A needs '
        '9-12 V on the U2D2 power hub / robot board), the 3-pin TTL cable, '
        'and try --scan-baud.'
    )


def survey(bus):
    """Ping and read every servo; return (all_ok, present_positions)."""
    ok = True
    positions = []
    print(f'\n{"ID":>3}  {"Joint":13}  {"Model":>5}  {"Pos":>4}  '
          f'{"Volt":>5}  {"Temp":>4}  {"Torque":>6}  Status')
    for servo_id, name in zip(SERVO_IDS, JOINT_NAMES):
        model, error = bus.ping(servo_id)
        if model is None:
            print(f'{servo_id:>3}  {name:13}  {"-":>5}  {"-":>4}  {"-":>5}  '
                  f'{"-":>4}  {"-":>6}  NO RESPONSE')
            positions.append(None)
            ok = False
            continue
        try:
            position = bus.read2(servo_id, ADDR_PRESENT_POSITION)
            voltage = bus.read1(servo_id, ADDR_PRESENT_VOLTAGE) / 10.0
            temperature = bus.read1(servo_id, ADDR_PRESENT_TEMPERATURE)
            torque = bus.read1(servo_id, ADDR_TORQUE_ENABLE)
        except PerroError as read_error:
            print(f'{servo_id:>3}  {name:13}  {model:>5}  {read_error}')
            positions.append(None)
            ok = False
            continue
        problems = []
        if model != AX12A_MODEL_NUMBER:
            problems.append(f'model {model} is not AX-12A')
        if error:
            problems.append(describe_error(error))
        if voltage < MIN_VOLTAGE:
            problems.append('LOW VOLTAGE')
        if temperature > MAX_TEMPERATURE:
            problems.append('HOT')
        ok = ok and not problems
        positions.append(position)
        print(f'{servo_id:>3}  {name:13}  {model:>5}  {position:>4}  '
              f'{voltage:>4.1f}V  {temperature:>3}C  '
              f'{"on" if torque else "off":>6}  {"; ".join(problems) or "OK"}')
    return ok, positions


def confirm(options, message):
    if options.yes:
        return
    print(f'\n{message}')
    if input('Type "yes" to continue: ').strip().lower() != 'yes':
        raise PerroError('Cancelled.')


def ramp(bus, start, end, seconds, rate):
    steps = max(1, math.ceil(seconds * rate))
    started = time.monotonic()
    for step in range(1, steps + 1):
        alpha = step / steps
        bus.send_goals([round(a + alpha * (b - a)) for a, b in zip(start, end)])
        sleep_until(started + step / rate)


def ease(bus, start, end, rate):
    distance = max(abs(a - b) for a, b in zip(start, end))
    ramp(bus, start, end, max(1.0, distance / EASE_TICKS_PER_SECOND), rate)


def sleep_until(deadline):
    remaining = deadline - time.monotonic()
    if remaining > 0:
        time.sleep(remaining)


def enable_torque(bus):
    for servo_id in SERVO_IDS:
        # Moving speed 0 = no speed cap; motion speed is set by the ramp.
        bus.write2(servo_id, ADDR_MOVING_SPEED, 0)
        bus.write1(servo_id, ADDR_TORQUE_ENABLE, 1)
    verify_torque(bus, 1)


def verify_torque(bus, expected):
    wrong = [
        servo_id for servo_id in SERVO_IDS
        if bus.read1(servo_id, ADDR_TORQUE_ENABLE) != expected
    ]
    if wrong:
        raise PerroError(
            f'Torque {"enable" if expected else "disable"} did not take '
            f'effect on servos {wrong}.'
        )


def stance_from(frames):
    return [round(sum(column) / len(frames)) for column in zip(*frames)]


def peak_ticks_per_second(frames, frame_period):
    step = max(
        abs(a - b)
        for first, second in zip(frames, frames[1:] + frames[:1])
        for a, b in zip(first, second)
    )
    return step / frame_period


def command_check(options):
    bus = open_bus(options)
    try:
        ok, positions = survey(bus)
    finally:
        bus.close()
    frames = load_sequence(options.sequence)
    stance = stance_from(frames)
    if all(position is not None for position in positions):
        offsets = [p - s for p, s in zip(positions, stance)]
        print(f'\nPresent - stance (ticks): {offsets}')
    print('\nConnection OK: all 12 servos respond.' if ok
          else '\nProblems found; fix them before moving the robot.')
    return 0 if ok else 1


def prepare(options):
    bus = open_bus(options)
    ok, positions = survey(bus)
    if not ok:
        bus.close()
        raise PerroError('Not all servos are healthy; run "check" for details.')
    return bus, positions


def new_stance(neutral):
    stance = list(neutral)
    for index, name in enumerate(JOINT_NAMES):
        sign = -1 if name[:2] in ('FR', 'RL') else 1
        if name.endswith('_hip_pitch'):
            stance[index] += sign * NEW_STANCE_HIP_PITCH_TICKS
        elif name.endswith('_knee'):
            stance[index] += sign * NEW_STANCE_KNEE_TICKS
    return stance


def command_stance(options):
    neutral = load_neutral(options.servo_map)
    stance = new_stance(neutral) if options.pose == 'new' else neutral
    bus, positions = prepare(options)
    try:
        confirm(options, f'The robot will move slowly to the {options.pose} '
                f'stance {stance} '
                'and hold it. Support the robot or put it on a stand.')
        enable_torque(bus)
        ease(bus, positions, stance, options.rate)
        print('Holding stance. Use "relax" to release torque.')
    finally:
        bus.close()
    return 0


def command_play(options):
    frames = load_sequence(options.sequence)
    stance = stance_from(frames)
    frame_period = options.cycle_period / len(frames)
    peak = peak_ticks_per_second(frames, frame_period)
    print(f'Sequence: {options.sequence} ({len(frames)} frames)')
    print(f'Cycle {options.cycle_period:.2f} s x {options.cycles} cycles, '
          f'{frame_period * 1000:.1f} ms per frame, peak joint speed '
          f'{peak:.0f} ticks/s (AX-12A max ~{AX12A_MAX_TICKS_PER_SECOND}).')
    if peak > AX12A_MAX_TICKS_PER_SECOND and not options.allow_fast:
        raise PerroError(
            'This cycle is faster than an AX-12A can move. Use a longer '
            f'--cycle-period (>= {options.cycle_period * peak / AX12A_MAX_TICKS_PER_SECOND:.2f} s) '
            'or pass --allow-fast.'
        )
    if options.dry_run:
        print(f'Dry run: stance {stance}, first frame {frames[0]}. '
              'Nothing sent.')
        return 0

    bus, positions = prepare(options)
    try:
        confirm(options, 'The robot will move to the stance, walk, then return '
                'to the stance and hold. Press Ctrl+C to stop; the servos then '
                'hold their last position. For the first test, put the robot '
                'on a stand with its legs off the ground.')
        enable_torque(bus)
        print('Easing to stance...')
        ease(bus, positions, stance, options.rate)
        print('Easing into the gait...')
        ramp(bus, stance, frames[0], 1.0, options.rate)
        last = frames[0]
        try:
            for cycle in range(options.cycles):
                started = time.monotonic()
                tick = 0
                while True:
                    tick += 1
                    elapsed = tick / options.rate
                    if elapsed >= options.cycle_period:
                        break
                    phase = elapsed / frame_period
                    index = int(phase)
                    alpha = phase - index
                    start = frames[index]
                    end = frames[(index + 1) % len(frames)]
                    last = [round(a + alpha * (b - a))
                            for a, b in zip(start, end)]
                    sleep_until(started + elapsed)
                    bus.send_goals(last)
                bus.send_goals(frames[0])
                last = frames[0]
                watched = SERVO_IDS[cycle % len(SERVO_IDS)]
                temperature = bus.read1(watched, ADDR_PRESENT_TEMPERATURE)
                voltage = bus.read1(watched, ADDR_PRESENT_VOLTAGE) / 10.0
                print(f'  cycle {cycle + 1}/{options.cycles} done '
                      f'(servo {watched}: {voltage:.1f} V, {temperature} C)')
                if temperature > MAX_TEMPERATURE or voltage < MIN_VOLTAGE:
                    raise PerroError(
                        f'Servo {watched} at {voltage:.1f} V / {temperature} C; '
                        'stopping.'
                    )
        except KeyboardInterrupt:
            print('\nStopped by user; servos hold their last position.')
            return 130
        print('Returning to stance...')
        ramp(bus, last, stance, 1.0, options.rate)
        print('Holding stance. Use "relax" to release torque.')
    finally:
        bus.close()
    return 0


def command_run(options):
    frames = load_sequence(options.sequence)
    neutral = load_neutral(options.servo_map)
    with open(options.sequence, encoding='utf-8') as sequence_file:
        packets = [
            bytes(int(value) for value in line.split(',')[17:])
            for line in sequence_file if line.strip()
        ]
    # The file stores positions only; rows are spread evenly over one cycle,
    # the same timing gait_player uses in simulation.
    if options.cycle_period is None:
        options.cycle_period = SPEED_CYCLE_PERIODS[options.speed]
    if options.cycle_period <= 0:
        raise PerroError('--cycle-period must be positive.')
    frame_period = options.cycle_period / len(packets)
    peak = peak_ticks_per_second(frames, frame_period)
    print(f'Sequence: {options.sequence} ({len(packets)} rows, sent as-is)')
    print(f'{options.cycle_period:.2f} s per cycle ({frame_period * 1000:.1f} ms '
          f'per row), {options.cycles} cycles.')
    if peak > AX12A_MAX_TICKS_PER_SECOND:
        print(f'  Note: the largest row step needs {peak:.0f} ticks/s; an '
              f'AX-12A manages ~{AX12A_MAX_TICKS_PER_SECOND}, so servos will '
              'not fully reach some rows at this speed.')

    bus, positions = prepare(options)
    try:
        confirm(options, 'The robot will move slowly to the neutral pose, hold '
                'it, ease to row 1, then play the file. Press Ctrl+C to stop; the servos then hold their last '
                'position. For the first test, put the robot on a stand.')
        enable_torque(bus)
        print(f'Easing to neutral {neutral}...')
        ease(bus, positions, neutral, options.rate)
        print(f'Holding neutral for {NEUTRAL_HOLD_SECONDS:.0f} s...')
        time.sleep(NEUTRAL_HOLD_SECONDS)
        print('Easing to row 1...')
        ease(bus, neutral, frames[0], options.rate)
        started = time.monotonic()
        for cycle in range(options.cycles):
            for row, packet in enumerate(packets):
                sleep_until(
                    started + (cycle * len(packets) + row) * frame_period
                )
                bus.port.clearPort()
                if bus.port.writePort(packet) != len(packet):
                    raise PerroError(f'Failed to send row {row + 1}.')
            print(f'  cycle {cycle + 1}/{options.cycles} done')
        print('Done; holding the last row. Use "relax" to release torque.')
    finally:
        bus.close()
    return 0


def command_relax(options):
    bus = open_bus(options)
    try:
        confirm(options, 'Torque will be turned off; the robot will sag or '
                'fall. Support it first.')
        for servo_id in SERVO_IDS:
            bus.write1(servo_id, ADDR_TORQUE_ENABLE, 0)
        verify_torque(bus, 0)
        print('Torque off on all servos.')
    finally:
        bus.close()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', help='Serial port (default: auto-detect U2D2).')
    parser.add_argument('--baud', type=int, default=57142,
                        help='Bus baud rate (default 57142, AX-12A baud '
                        'register value 34).')
    parser.add_argument('--scan-baud', action='store_true',
                        help='Try common AX-12A baud rates.')
    parser.add_argument('--motion', choices=tuple(MOTION_FILES),
                        default='forward',
                        help='Which walk to use (default forward).')
    parser.add_argument('--sequence',
                        help='front.txt-format sequence file; overrides '
                        '--motion.')
    parser.add_argument('--servo-map', default=DEFAULT_SERVO_MAP,
                        help='servo_map.yaml with hardware_home_ticks (neutral).')
    parser.add_argument('--rate', type=float, default=50.0,
                        help='Goal update rate in Hz (default 50).')
    parser.add_argument('-y', '--yes', action='store_true',
                        help='Skip the safety confirmation prompt.')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('check', help='Check the connection; no motion.')
    stance = commands.add_parser(
        'stance', help='Move slowly to the old or new stance and hold.'
    )
    stance.add_argument(
        'pose', nargs='?', choices=('old', 'new'), default='old',
        help='old = neutral (hardware_home_ticks, Perro/stance.txt); '
        'new = taller simulation stance (default: old).',
    )
    play = commands.add_parser('play', help='Play the walking sequence.')
    play.add_argument('--cycle-period', type=float, default=2.0,
                      help='Seconds per full sequence cycle (default 2.0).')
    play.add_argument('--cycles', type=int, default=3,
                      help='Number of cycles to play (default 3).')
    play.add_argument('--allow-fast', action='store_true',
                      help='Allow cycles faster than the AX-12A can follow.')
    play.add_argument('--dry-run', action='store_true',
                      help='Validate and print the plan without moving.')
    run = commands.add_parser(
        'run', help='Send the sequence file rows as-is at a fixed rate.'
    )
    run.add_argument('--speed', choices=tuple(SPEED_CYCLE_PERIODS),
                     default='normal',
                     help='Cycle time preset: ' + ', '.join(
                         f'{name} = {period} s'
                         for name, period in SPEED_CYCLE_PERIODS.items()
                     ) + ' per pass (default normal).')
    run.add_argument('--cycle-period', type=float,
                     help='Exact seconds per pass through the file; '
                     'overrides --speed.')
    run.add_argument('--cycles', type=int, default=3,
                     help='Number of passes through the file (default 3).')
    commands.add_parser('relax', help='Turn torque off on all servos.')
    options = parser.parse_args()
    if options.sequence is None:
        options.sequence = os.path.join(
            os.path.dirname(DEFAULT_SEQUENCE), MOTION_FILES[options.motion]
        )
    handlers = {
        'check': command_check,
        'stance': command_stance,
        'play': command_play,
        'run': command_run,
        'relax': command_relax,
    }
    try:
        return handlers[options.command](options)
    except PerroError as error:
        print(f'\nERROR: {error}')
        return 1
    except KeyboardInterrupt:
        print('\nStopped by user; servos hold their last position.')
        return 130


if __name__ == '__main__':
    sys.exit(main())
