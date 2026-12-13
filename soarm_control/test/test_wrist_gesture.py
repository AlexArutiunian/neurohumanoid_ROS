import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import pytest

from soarm_control.utils.wrist_gesture import WristGesture


def wave():
    return WristGesture([30, -30, 0], 2077, (20, 4075), math.radians(18), math.radians(24), 51, 0.0)


@pytest.mark.parametrize('limit', [2.5, 11])
def test_return_with_lag(limit):
    gesture = wave()
    pos = gesture.origin
    path = []
    for i in range(640):
        cmd = gesture.step(pos, 0.05, i * 0.05)
        assert abs(cmd - pos) <= 51.01
        pos += min(limit, max(-limit, cmd - pos))
        path.append(pos)
        if not gesture.targets:
            break
    assert not gesture.targets and (max(path), min(path), pos) == (2418, 1736, 2077)
    assert i * 0.05 > 20 if limit == 2.5 else i * 0.05 < 11


def test_stall_does_not_trigger_reverse_motion():
    gesture = wave()
    with pytest.raises(RuntimeError, match='stalled.*target=2418'):
        for i in range(40):
            gesture.step(2077, 0.05, i * 0.05)
    assert gesture.targets == [2418, 1736, 2077]


@pytest.mark.parametrize('limit', [12, 19])
def test_fast_full_stroke_and_return_under_three_seconds(limit):
    gesture = WristGesture([30, -30, 0], 2077, (20, 4075), 0.2, 0.4, 51, 0.0, fast=True)
    pos, path = gesture.origin, []
    for i in range(1, 150):
        cmd = gesture.step(pos, 0.02, i * 0.02)
        assert abs(cmd - pos) <= 51.01
        pos += min(limit, max(-limit, round(cmd) - pos))
        path.append(pos)
        if not gesture.targets:
            break
    assert not gesture.targets and (max(path), min(path), pos) == (2418, 1736, 2077)
    assert path.index(2418) < path.index(1736)


def test_fast_timeout_does_not_change_recovery_profile():
    gesture = WristGesture([30, -30, 0], 2077, (20, 4075), 0.2, 0.4, 51, 0.0, fast=True)
    with pytest.raises(RuntimeError, match='timed out'):
        gesture.step(2077, 0.02, 3.0)
    recovery = WristGesture([], 1770, (20, 4075), 0.2, 0.4, 51, 0.0, fast=True, return_to=2077)
    assert not recovery.fast and recovery.timeout > 3 and recovery.targets == [2077]


def test_only_final_leg_gets_grace_after_slow_extrema():
    # Simulate the observed 1.064 s / 2.884 s reversals at 50 Hz.
    gesture = WristGesture([30, -30, 0], 2070, (20, 4075), 0.3, 0.4, 51, 0.0, fast=True)
    pos = gesture.origin
    reached = []
    for i in range(1, 226):
        now = i * 0.02 + 0.004
        remaining = len(gesture.targets)
        limit = {3: 7.3, 2: 8.1, 1: 6.5}[remaining]
        assert gesture.timeout == (4.5 if remaining == 1 else 3.0)
        cmd = gesture.step(pos, 0.02, now)
        pos += min(limit, max(-limit, round(cmd) - pos))
        if len(gesture.targets) != remaining:
            reached.append((now, pos))
        if not gesture.targets:
            break
    assert [p for _, p in reached] == [2411, 1729, 2070]
    assert [t for t, _ in reached[:2]] == pytest.approx([1.064, 2.884], abs=0.03)
    assert 4 < reached[-1][0] < 4.5


def test_wave_returns_to_configured_neutral_from_offset_pose():
    gesture = WristGesture([30, -30, 0], 2000, (20, 4075), 0.3, 0.4, 51, 0.0, fast=True, neutral=2048)
    pos = 2000
    assert gesture.targets == [2341, 1659, 2048]
    for i in range(1, 226):
        pos = gesture.step(pos, 0.02, i * 0.02)
        if not gesture.targets:
            break
    assert not gesture.targets and pos == 2048 and gesture.origin == 2048
