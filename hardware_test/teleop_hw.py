#!/usr/bin/env python3
"""Keyboard teleop for the physical Perro robot (no ROS needed).

Same keys as teleop_twist_keyboard (and the simulation teleop_gait node):

      i            forward
  j   k   l        turn left / stop / turn right
      ,            backward
  J       L        (Shift) sideways left / right

  space  stop (neutral)     1 / 2 / 3  slow / normal / fast
  q      return to neutral and quit     Ctrl+C  stop at once, hold pose

A motion keeps looping until another key is pressed. Every change eases from
the pose being held to the first row of the new motion (or to neutral); the
walking rows are then sent exactly as stored in the *_corrected.txt files,
evenly spread over the cycle period, the same as perro_hw.py run.
"""

import argparse
import os
import select
import sys
import termios
import time
import tty

from perro_hw import (
    ADDR_PRESENT_TEMPERATURE,
    ADDR_PRESENT_VOLTAGE,
    AX12A_MAX_TICKS_PER_SECOND,
    confirm,
    DEFAULT_SEQUENCE,
    DEFAULT_SERVO_MAP,
    ease,
    enable_torque,
    load_neutral,
    load_sequence,
    MAX_TEMPERATURE,
    MIN_VOLTAGE,
    MOTION_FILES,
    NEUTRAL_HOLD_SECONDS,
    PerroError,
    prepare,
    SERVO_IDS,
    SPEED_CYCLE_PERIODS,
)


KEYS = {
    'i': 'forward',
    ',': 'backward',
    'J': 'left',
    'L': 'right',
    'j': 'turn_left',
    'l': 'turn_right',
    'k': None,
    ' ': None,
}
SPEED_KEYS = {'1': 'slow', '2': 'normal', '3': 'fast'}
# Fastest the pose is eased between motions; short eases take ease_seconds.
TELEOP_EASE_TICKS_PER_SECOND = 400


def load_motions(config_dir):
    """Return {motion: (tick rows, raw sync-write packets)} for every motion."""
    motions = {}
    for motion, file_name in MOTION_FILES.items():
        path = os.path.join(config_dir, file_name)
        frames = load_sequence(path)
        with open(path, encoding='utf-8') as sequence_file:
            packets = [
                bytes(int(value) for value in line.split(',')[17:])
                for line in sequence_file if line.strip()
            ]
        motions[motion] = (frames, packets)
    return motions


def read_key(timeout):
    """Return one pressed key, or None if none arrives within timeout."""
    ready, _, _ = select.select([sys.stdin], [], [], max(0.0, timeout))
    return sys.stdin.read(1) if ready else None


class Teleop:
    def __init__(self, bus, motions, neutral, options):
        self.bus = bus
        self.motions = motions
        self.neutral = neutral
        self.options = options
        self.cycle_period = options.cycle_period
        self.motion = None        # motion playing (None = neutral)
        self.ticks = list(neutral)  # pose last commanded
        self.ease = None          # (start time, from ticks, to ticks, seconds)
        self.row = 0
        self.next_row_time = None
        self.cycles = 0

    def status(self, text):
        print(f'\r\033[K[{self.cycle_period:.1f} s/cycle] {text}', end='',
              flush=True)

    def request(self, motion, now):
        if motion == self.motion:
            return
        self.motion = motion
        target = self.neutral if motion is None else self.motions[motion][0][0]
        distance = max(abs(a - b) for a, b in zip(self.ticks, target))
        seconds = max(self.options.ease_seconds,
                      distance / TELEOP_EASE_TICKS_PER_SECOND)
        self.ease = (now, list(self.ticks), target, seconds)
        self.status(f'easing to {motion or "neutral"}')

    def set_speed(self, name):
        self.cycle_period = SPEED_CYCLE_PERIODS[name]
        self.status(f'speed {name}; {self.motion or "neutral"}')

    def step(self, now):
        """Send whatever is due; return seconds until the next send."""
        rate_period = 1.0 / self.options.rate
        if self.ease is not None:
            started, start, end, seconds = self.ease
            alpha = min(1.0, (now - started) / seconds)
            self.ticks = [round(a + alpha * (b - a)) for a, b in zip(start, end)]
            self.bus.send_goals(self.ticks)
            if alpha < 1.0:
                return rate_period
            self.ease = None
            if self.motion is None:
                self.status('neutral (stopped)')
                return rate_period
            # The ease ended on row 1; play the next rows from here.
            self.row = 0
            self.next_row_time = now + self.cycle_period / len(self.motions[self.motion][1])
            self.status(f'{self.motion}')
            return self.next_row_time - now
        if self.motion is None:
            return rate_period

        frames, packets = self.motions[self.motion]
        if now >= self.next_row_time:
            self.row = (self.row + 1) % len(packets)
            self.bus.port.clearPort()
            if self.bus.port.writePort(packets[self.row]) != len(packets[self.row]):
                raise PerroError(f'Failed to send {self.motion} row {self.row + 1}.')
            self.ticks = list(frames[self.row])
            # Schedule from the planned time so row timing does not drift.
            self.next_row_time = max(
                self.next_row_time + self.cycle_period / len(packets), now
            )
            if self.row == 0:
                self.cycles += 1
                self.check_health()
        return self.next_row_time - time.monotonic()

    def check_health(self):
        watched = SERVO_IDS[self.cycles % len(SERVO_IDS)]
        temperature = self.bus.read1(watched, ADDR_PRESENT_TEMPERATURE)
        voltage = self.bus.read1(watched, ADDR_PRESENT_VOLTAGE) / 10.0
        if temperature > MAX_TEMPERATURE or voltage < MIN_VOLTAGE:
            print(f'\nServo {watched} at {voltage:.1f} V / {temperature} C; '
                  'stopping. Let it cool or charge the battery.')
            self.request(None, time.monotonic())


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', help='Serial port (default: auto-detect).')
    parser.add_argument('--baud', type=int, default=57142,
                        help='Bus baud rate (default 57142).')
    parser.add_argument('--scan-baud', action='store_true',
                        help='Try common AX-12A baud rates.')
    parser.add_argument('--config-dir', default=os.path.dirname(DEFAULT_SEQUENCE),
                        help='Folder with the *_corrected.txt files.')
    parser.add_argument('--servo-map', default=DEFAULT_SERVO_MAP,
                        help='servo_map.yaml with hardware_home_ticks (neutral).')
    parser.add_argument('--speed', choices=tuple(SPEED_CYCLE_PERIODS),
                        default='slow',
                        help='Starting speed (default slow); 1/2/3 change it.')
    parser.add_argument('--cycle-period', type=float,
                        help='Exact starting seconds per cycle; overrides --speed.')
    parser.add_argument('--ease-seconds', type=float, default=0.5,
                        help='Shortest ease between motions (default 0.5).')
    parser.add_argument('--rate', type=float, default=50.0,
                        help='Goal update rate while easing, Hz (default 50).')
    parser.add_argument('-y', '--yes', action='store_true',
                        help='Skip the safety confirmation prompt.')
    options = parser.parse_args()
    if options.cycle_period is None:
        options.cycle_period = SPEED_CYCLE_PERIODS[options.speed]
    if options.cycle_period <= 0 or options.ease_seconds <= 0:
        parser.error('--cycle-period and --ease-seconds must be positive.')
    if not sys.stdin.isatty():
        parser.error('run this in a terminal; it reads keys from the keyboard.')

    try:
        motions = load_motions(options.config_dir)
        neutral = load_neutral(options.servo_map)
        for motion, (frames, _) in motions.items():
            step = max(abs(a - b) for first, second in zip(frames, frames[1:] + frames[:1])
                       for a, b in zip(first, second))
            print(f'{motion:>10}: {len(frames)} rows, full AX-12A tracking at '
                  f'cycle >= {step * len(frames) / AX12A_MAX_TICKS_PER_SECOND:.1f} s')
        bus, positions = prepare(options)
    except PerroError as error:
        print(f'\nERROR: {error}')
        return 1

    try:
        confirm(options, 'The robot will move slowly to neutral and then follow '
                'the keyboard. For the first test, put it on a stand.')
        enable_torque(bus)
        print(f'Easing to neutral {neutral}...')
        ease(bus, positions, neutral, options.rate)
        time.sleep(NEUTRAL_HOLD_SECONDS)
        print(__doc__[__doc__.index('      i'):__doc__.index('A motion')].rstrip())
        teleop = Teleop(bus, motions, neutral, options)
        teleop.status('neutral (stopped)')
        saved = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)
        try:
            wait = 0.0
            while True:
                key = read_key(wait)
                now = time.monotonic()
                if key == 'q':
                    teleop.request(None, now)
                    while teleop.ease is not None:
                        time.sleep(teleop.step(time.monotonic()))
                    break
                if key in KEYS:
                    teleop.request(KEYS[key], now)
                elif key in SPEED_KEYS:
                    teleop.set_speed(SPEED_KEYS[key])
                wait = teleop.step(time.monotonic())
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
            print()
        print('Holding neutral. Use "python3 perro_hw.py relax" to release torque.')
    except PerroError as error:
        print(f'\nERROR: {error}')
        return 1
    except KeyboardInterrupt:
        print('\nStopped by user; servos hold their last position.')
        return 130
    finally:
        bus.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
