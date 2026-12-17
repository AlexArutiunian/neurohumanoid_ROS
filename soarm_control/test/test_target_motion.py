import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from soarm_control.utils.target_motion import DirectionTarget
from soarm_control.utils.wrist_orientation import rotation


def test_camera_motion_does_not_move_a_stationary_world_target():
    t = DirectionTarget()
    t.observe([0.2, 0, 1], 10.0, 10.0)
    ray = t.camera_ray(rotation(1, 0.1), 10.1, 0.5)
    assert 0 < ray[0] < 0.2


def test_lost_target_continues_last_motion_then_expires():
    t = DirectionTarget()
    t.observe([0.1, 0, 1], 10.0, 10.0)
    t.observe([0.2, 0, 1], 10.2, 10.2)
    ray = t.camera_ray(np.eye(3), 10.4, 1.2, extrapolate=True)
    assert ray[0] > 0.2
    assert t.camera_ray(np.eye(3), 12.0, 1.2, extrapolate=True) is None
    t.clear()
    assert t.camera_ray(np.eye(3), 12.0, 1.2) is None


def test_prediction_velocity_is_bounded():
    t = DirectionTarget()
    t.observe([0, 0, 1], 1.0, 1.0)
    t.observe([10, 0, 1], 1.1, 1.1)
    assert np.linalg.norm(t.velocity) <= 0.8


def test_search_only_moves_towards_departure_side_and_finishes():
    from soarm_control.utils.target_motion import PanSearch

    s = PanSearch()
    s.start(10.0, 1000.0, -1.0, (0.0, 2000.0), 100.0, 16.0)
    assert s.target(10.0, 1000.0) == 900.0
    assert s.target(12.0, 905.0) is None
    assert s.target(15.0, 1000.0) is None
    assert s.target(16.0, 1000.0) is None


def test_search_clips_to_limits_and_respects_timeout_or_blocked_direction():
    from soarm_control.utils.target_motion import PanSearch

    s = PanSearch()
    s.start(0.0, 1950.0, 1.0, (100.0, 2000.0), 100.0, 16.0)
    assert s.target(1.0, 1950.0) == 2000.0
    assert s.target(1.0, 1950.0, blocked_direction=1.0) is None
    assert s.target(17.0, 1950.0) is None
    s.clear()
    assert s.target(18.0, 1950.0) is None


def test_search_direction_uses_observed_side_and_actual_pan_axis():
    from soarm_control.utils.target_motion import search_direction

    camera = np.column_stack(([0, -1.0, 0], [0, 0, -1.0], [1.0, 0, 0]))
    for side in [-1, 1]:
        direction = np.array([1.0, side * 0.5, 0.1])
        for axis in [-1, 1]:
            positive_pan = rotation(2, axis * 0.01) @ camera
            sign, meta = search_direction(direction, np.zeros(3), camera, positive_pan)
            assert sign == side * axis and meta['reason'] == 'observed_side'


def test_opposing_velocity_cannot_reverse_departure_side():
    from soarm_control.utils.target_motion import search_direction

    camera = np.column_stack(([0, -1.0, 0], [0, 0, -1.0], [1.0, 0, 0]))
    sign, meta = search_direction(
        np.array([1.0, 0.5, 0.1]), np.array([0.0, -0.5, 0.0]), camera, rotation(2, 0.01) @ camera
    )
    assert sign == 1.0 and meta['discard_prediction']


def test_departure_direction_handles_world_heading_wrap():
    import math

    from soarm_control.utils.target_motion import search_direction

    camera = rotation(2, math.radians(175)) @ np.column_stack(([0, -1.0, 0], [0, 0, -1.0], [1.0, 0, 0]))
    direction = rotation(2, math.radians(30)) @ camera[:, 2]
    sign, meta = search_direction(direction, np.zeros(3), camera, rotation(2, 0.01) @ camera)
    assert sign == 1.0 and abs(meta['edge_deg'] - 30) < 1e-6


def test_away_chooses_longer_side_before_clipping():
    from soarm_control.utils.target_motion import away_turn

    assert away_turn(2795, (713, 3407)) == -90
    assert away_turn(1700, (713, 3407)) == 90
    assert away_turn(2100, (713, 3407)) == -90
    assert away_turn(2048, (1536, 2304)) == -45


def test_voice_here_accounts_for_current_yaw():
    import math

    from soarm_control.utils.target_motion import sound_turn

    for side in (-1, 1):
        angle = math.radians(180 + 30 * side)
        forward = rotation(2, angle)[:, 0]
        shifted = rotation(2, angle - 0.01)[:, 0]
        assert sound_turn(forward, shifted, 180, 30 * side) == 0
        assert abs(sound_turn(forward, shifted, 180, -30 * side) - 60 * side) < 1e-6
