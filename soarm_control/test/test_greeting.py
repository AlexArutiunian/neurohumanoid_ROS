"""Simulated clock and reservation service. No bus, audio or live ROS commands."""

import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
logic = pytest.importorskip('soarm_control.nodes.main_logic_node')


@pytest.mark.parametrize(
    'case', ['immediate', 'busy', 'stop', 'hold', 'restart', 'disabled', 'late', 'stale', 'lost_race']
)
def test_greeting_wait(monkeypatch, case):
    node = Mock()
    clock = Mock()
    now = 0.0
    calls = []
    cmd = logic.TrackingCommand
    node.tracker = cmd(sample=1, generation=1, tracker_id=1, can_yield=case == 'stale')

    def sleep(dt):
        nonlocal now
        now += dt
        if case != 'stale':
            node.tracker = cmd(
                sample=int(now * 1000) + 1,
                generation=2 if case == 'hold' else 1,
                tracker_id=2 if case == 'restart' else 1,
                can_yield=now >= 0.5 and case != 'busy',
            )

    def reserve(ticket, acquire):
        nonlocal now
        assert ticket == 'one'
        calls.append(acquire)
        if case == 'disabled':
            return logic.ReserveArm.Response(message='driver disabled')
        if acquire and case != 'immediate' and (len(calls) == 1 or (case == 'lost_race' and len(calls) == 2)):
            return logic.ReserveArm.Response(message='tracking priority: tracking')
        if case == 'late':
            now = 3.1
        return logic.ReserveArm.Response(success=True, message='reserved' if acquire else 'released')

    clock.monotonic.side_effect = lambda: now
    clock.sleep.side_effect = sleep
    monkeypatch.setattr(logic, 'time', clock)
    node.reserve_arm.side_effect = reserve
    reply = logic.MainLogicNode.reserve_greeting(node, 'one')
    assert reply.success == (case in ('stop', 'immediate', 'lost_race'))
    assert calls == {'late': [True, True, False], 'lost_race': [True] * 3, 'stop': [True, True]}.get(case, [True])
    if case in ('disabled', 'immediate'):
        assert now == 0
    elif case in ('busy', 'stale'):
        assert 3 <= now < 3.06
    elif case in ('hold', 'restart'):
        assert now < 0.1
