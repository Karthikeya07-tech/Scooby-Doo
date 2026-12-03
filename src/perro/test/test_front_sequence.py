from pathlib import Path

from perro.gait_player import (
    _format_front_row,
    _interpolate_frames,
    _load_front_sequence,
    _rebase_tick_frames,
    _simulation_frames_from_ticks,
    _stance_ticks,
    JOINT_NAMES,
)
import pytest


HARDWARE_HOME_TICKS = [
    512, 359, 512, 512, 665, 512, 512, 359, 512, 512, 665, 512
]


def test_front_sequence_loads_all_servo_frames():
    sequence_path = Path(__file__).parents[1] / 'config' / 'front.txt'

    frames = _load_front_sequence(sequence_path)

    assert len(frames) == 49
    assert all(len(frame) == len(JOINT_NAMES) for frame in frames)
    assert frames[0] == [514, 450, 438, 528, 647, 562, 526, 349, 479, 523, 588, 586]


def test_front_sequence_centres_cycle_mean_on_base_pose():
    sequence = [
        [100 + index for index in range(12)],
        [110 + index for index in range(12)],
        [130 + index for index in range(12)],
    ]

    frames = _rebase_tick_frames(sequence, HARDWARE_HOME_TICKS)

    assert frames[0] == [tick - 13 for tick in HARDWARE_HOME_TICKS]
    assert frames[1] == [tick - 3 for tick in HARDWARE_HOME_TICKS]
    assert frames[2] == [tick + 17 for tick in HARDWARE_HOME_TICKS]


def test_front_sequence_legs_share_the_same_mean_offset_from_stance():
    sequence_path = Path(__file__).parents[1] / 'config' / 'front.txt'
    stance = _stance_ticks(HARDWARE_HOME_TICKS, 34, 65)

    frames = _rebase_tick_frames(_load_front_sequence(sequence_path), stance)

    for index in range(len(JOINT_NAMES)):
        mean = sum(frame[index] for frame in frames) / len(frames)
        assert mean == pytest.approx(stance[index], abs=0.5)


def test_rebased_sequence_rejects_ticks_outside_servo_range():
    sequence = [[0] * len(JOINT_NAMES), [1023] * len(JOINT_NAMES)]

    with pytest.raises(ValueError, match='exceeds the hardware tick range'):
        _rebase_tick_frames(sequence, HARDWARE_HOME_TICKS)


def test_simulation_frames_offset_from_sim_home_and_respect_joint_limits():
    tick_frames = _rebase_tick_frames(
        [[100] * len(JOINT_NAMES), [102] * len(JOINT_NAMES)],
        HARDWARE_HOME_TICKS,
    )
    home_positions = [0.0] * len(JOINT_NAMES)
    calibration = [
        {'direction': 1, 'radians_per_unit': 0.005118268}
        for _ in JOINT_NAMES
    ]
    limits = {name: (-1.0, 1.0) for name in JOINT_NAMES}

    frames = _simulation_frames_from_ticks(
        tick_frames,
        HARDWARE_HOME_TICKS,
        home_positions,
        calibration,
        limits,
    )

    assert frames[0] == pytest.approx([-0.005118268] * len(JOINT_NAMES))
    assert frames[1] == pytest.approx([0.005118268] * len(JOINT_NAMES))
    assert all(
        limits[name][0] <= position <= limits[name][1]
        for frame in frames
        for name, position in zip(JOINT_NAMES, frame)
    )


def test_interpolation_blends_keyframes_and_wraps_to_first_frame():
    frames = [[0.0, 10.0], [1.0, 20.0], [2.0, 30.0]]

    assert _interpolate_frames(frames, 0.0) == (0, [0.0, 10.0])
    assert _interpolate_frames(frames, 1.5) == (1, pytest.approx([1.5, 25.0]))
    assert _interpolate_frames(frames, 2.5) == (2, pytest.approx([1.0, 20.0]))
    assert _interpolate_frames(frames, 3.0) == (0, [0.0, 10.0])


def test_stance_ticks_mirror_hip_pitch_and_knee_offsets():
    stance = _stance_ticks(HARDWARE_HOME_TICKS, 34, 65)

    assert stance == [
        512, 393, 577, 512, 631, 447, 512, 393, 577, 512, 631, 447
    ]


def test_step_scale_shrinks_motion_about_the_base_pose():
    sequence = [[100] * len(JOINT_NAMES), [140] * len(JOINT_NAMES)]

    frames = _rebase_tick_frames(sequence, HARDWARE_HOME_TICKS, 0.5)

    assert frames[0] == [tick - 10 for tick in HARDWARE_HOME_TICKS]
    assert frames[1] == [tick + 10 for tick in HARDWARE_HOME_TICKS]


def test_formatted_rows_round_trip_through_the_sequence_loader(tmp_path):
    sequence_path = Path(__file__).parents[1] / 'config' / 'front.txt'
    frames = _load_front_sequence(sequence_path)
    output_path = tmp_path / 'round_trip.txt'

    output_path.write_text(
        ''.join(_format_front_row(frame) + '\n' for frame in frames)
    )

    assert output_path.read_text() == sequence_path.read_text()
