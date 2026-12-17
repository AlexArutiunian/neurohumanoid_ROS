import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from soarm_control.utils.servo_bus import ServoBus
from soarm_control.utils.wrist_orientation import JOINTS


@pytest.fixture
def fake_bus(monkeypatch):
    calls = []
    registers = {33: 0, 31: 0, 40: 0, 56: 2048, 62: 120, 63: 25, 60: 0, 65: 0, 42: 2048, 66: 0, 13: 70, 3: 777}
    handler = MagicMock()
    handler.read1ByteTxRx.side_effect = lambda port, mid, addr: (registers[addr], 0, 0)
    handler.read2ByteTxRx.side_effect = lambda port, mid, addr: (
        registers[addr] | (registers[63] << 8) if addr == 62 else registers[addr],
        0,
        0,
    )

    def write(port, mid, addr, value):
        calls.append((mid, addr, value))
        return 0, 0

    handler.write1ByteTxRx.side_effect = write
    handler.write2ByteTxRx.side_effect = write
    port = MagicMock()
    port.openPort.return_value = port.setBaudRate.return_value = True
    monkeypatch.setitem(
        sys.modules,
        'scservo_sdk',
        SimpleNamespace(PortHandler=lambda _: port, PacketHandler=lambda _: handler, COMM_SUCCESS=0),
    )
    monkeypatch.setattr('soarm_control.utils.servo_bus.fcntl.ioctl', lambda *_: None)
    calibration = {
        n: dict(id=i + 1, range_min=100, range_max=4000, homing_offset=0)
        for i, n in enumerate(JOINTS + ['gripper'])
    }
    return lambda speed=0.05, **kw: ServoBus('mock', calibration, speed, 11.0, 13.0, **kw), calls, registers


def test_connect_and_disabled_command_never_write(fake_bus):
    create, calls, _ = fake_bus
    bus = create()
    assert calls == []
    with pytest.raises(RuntimeError):
        bus.command(bus.positions)
    assert calls == []
    bus.close()


def test_hold_targets_are_loaded_before_any_torque_enable(fake_bus):
    create, calls, _ = fake_bus
    bus = create()
    bus.enable_hold(bus.positions)
    first_torque = next(i for i, (_, addr, _) in enumerate(calls) if addr == 40)
    assert sum(addr == 42 for _, addr, _ in calls[:first_torque]) == 6
    assert all(v == 2048 for _, addr, v in calls if addr == 42)
    bus.close()


def test_unsafe_telemetry_prevents_enable(fake_bus):
    create, calls, regs = fake_bus
    regs[63] = 60
    with pytest.raises(RuntimeError):
        create()
    assert calls == []


def test_invalid_target_validated_before_first_write(fake_bus):
    create, calls, _ = fake_bus
    bus = create()
    bus.enable_hold(bus.positions)
    calls.clear()
    goal = dict(bus.positions)
    goal['gripper'] = 3000
    with pytest.raises(RuntimeError):
        bus.command(goal)
    assert calls == []
    bus.close()


def test_adopting_verified_hold_never_writes_before_enable(fake_bus):
    create, calls, regs = fake_bus
    regs[40] = 1
    with pytest.raises(RuntimeError):
        create()
    bus = create(adopt_existing_hold=True)
    assert calls == [] and not bus.armed
    bus.close()
    regs[42] = 2200
    with pytest.raises(RuntimeError):
        create(adopt_existing_hold=True)
    assert calls == []


def test_unchanged_goals_are_not_repeated_and_elbow_is_addressed(fake_bus):
    create, calls, _ = fake_bus
    bus = create()
    bus.enable_hold(bus.positions)
    calls.clear()
    goal = dict(bus.positions)
    for value in [2047, 2047, 2046, 2046, 2045]:
        goal['elbow_flex'] = value
        bus.command(goal)
    assert calls == [(3, 42, 2047), (3, 42, 2046), (3, 42, 2045)]
    assert bus.write_counts['elbow_flex'] == 3
    assert bus.write_counts['wrist_roll'] == 0
    bus.close()


def test_thermal_hold_still_stops_at_current_position(fake_bus):
    create, calls, regs = fake_bus
    bus = create()
    bus.enable_hold(bus.positions)
    goal = dict(bus.positions)
    goal['elbow_flex'] = 2045
    bus.command(goal)
    calls.clear()
    regs[63] = 60
    bus.last_health = 0
    with pytest.raises(RuntimeError):
        bus.read()
    bus.hold()
    assert (3, 42, 2048) in calls
    bus.close()


def test_thermal_limit_cannot_bypass_firmware_margin(fake_bus):
    create, calls, regs = fake_bus
    regs[13] = 65
    with pytest.raises(RuntimeError):
        create(max_temperature=60)
    assert calls == []


def test_fifty_degrees_is_not_a_hard_fault_below_sixty_limit(fake_bus):
    create, _, regs = fake_bus
    regs[63] = 50
    bus = create(max_temperature=60)
    assert bus.health['wrist_roll']['temperature'] == 50
    bus.close()


def test_native_profile_is_explicit_and_does_not_change_goal_guard(fake_bus):
    import math

    create, calls, _ = fake_bus
    bus = create(motor_speed_rad=math.radians(12), motor_acceleration=254)
    assert calls == []
    bus.enable_hold(bus.positions)
    assert sum(addr == 41 and value == 254 for _, addr, value in calls) == 6
    assert sum(addr == 46 and value == 137 for _, addr, value in calls) == 6
    # Faster catch-up must not permit farther queued position targets.
    calls.clear()
    goal = dict(bus.positions)
    goal['elbow_flex'] = 2065
    with pytest.raises(RuntimeError):
        bus.command(goal)
    assert calls == []
    bus.close()


def test_confirm_stop_preserves_explicit_fixed_joint_goal(fake_bus):
    create, calls, _ = fake_bus
    bus = create()
    bus.enable_hold(bus.positions)
    goal = dict(bus.positions)
    goal['shoulder_lift'] = 2050
    bus.command(goal)
    calls.clear()
    assert bus.confirmed_stop(goal=goal)
    assert bus.last_written_goal['shoulder_lift'] == 2050
    assert not any(mid == 2 and addr == 42 and value == 2048 for mid, addr, value in calls)
    bus.close()


def test_adopt_allows_small_stationary_loaded_servo_error_without_writes(fake_bus):
    create, calls, regs = fake_bus
    regs[40] = 1
    regs[42] = 2056
    bus = create(adopt_existing_hold=True)
    assert calls == [] and not bus.armed
    bus.close()


def test_wave_speed_is_volatile_wrist_only_and_verified(fake_bus):
    create, calls, regs = fake_bus
    bus = create()
    with pytest.raises(RuntimeError):
        bus.wrist_profile(True)
    assert calls == []
    bus.enable_hold(bus.positions)
    calls.clear()
    regs[46] = 967
    bus.wrist_profile(True)
    regs[46] = 33
    bus.wrist_profile(False)
    assert calls == [(5, 46, 967), (5, 46, 33)]
    with pytest.raises(RuntimeError, match='readback'):
        bus.wrist_profile(True)
    bus.close()


def test_cooling_keeps_all_other_guards(fake_bus):
    create, calls, regs = fake_bus
    bus = create()
    regs[63] = 67
    bus.last_health = 0
    bus.read(monitor_temperature=True)
    assert all(h['temperature'] == 67 for h in bus.health.values())
    with pytest.raises(RuntimeError, match='unsafe telemetry'):
        bus.read()
    regs[65] = 1
    bus.last_health = 0
    with pytest.raises(RuntimeError, match='unsafe telemetry'):
        bus.read(monitor_temperature=True)
    assert not calls
    bus.close()


def test_fast_tracking_native_speed_only_for_selected_axes(fake_bus):
    import math

    create, calls, regs = fake_bus
    regs[46] = round(24 * 4096 / 360)
    fast = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    bus = create(speed=math.radians(12), motor_speed_rad=math.radians(20), fast_joints=fast)
    assert not calls
    bus.enable_hold(bus.positions)
    limits = {mid: value for mid, addr, value in calls if addr == 46}
    for i, joint in enumerate(JOINTS + ['gripper'], 1):
        assert limits[i] == round((24 if joint in fast else 20) * 4096 / 360)
    bus.close()
    with pytest.raises(ValueError):
        create(fast_joints=['wrist_roll'])

    calls.clear()
    regs[46] = 0
    bus = create(speed=math.radians(12), motor_speed_rad=math.radians(20), fast_joints=fast)
    with pytest.raises(RuntimeError, match='readback'):
        bus.enable_hold(bus.positions)
    assert all(addr != 40 for _, addr, _ in calls)
    bus.close()


@pytest.mark.parametrize('case', ['spike', 'confirmed', 'mixed', 'firmware', 'warm', 'status', 'timeout', 'stale'])
def test_temperature_spike_checks_fresh_bus_replies(fake_bus, case):
    create, writes, regs = fake_bus
    regs[63] = 51 if case == 'warm' else 32
    logs = []
    bus = create(temperature_log=logs.append)
    raw = 70 if case == 'firmware' else 63
    pair = 62 if case == 'confirmed' else 33
    direct = 62 if case in ('confirmed', 'mixed') else 32
    reads = []
    read = bus.read_register

    def reply(name, addr, size):
        if name == 'shoulder_pan':
            reads.append(addr)
            if addr == 62:
                return 120 | ((raw if reads.count(62) == 1 else pair) << 8)
            if addr == 63:
                if case == 'timeout':
                    raise RuntimeError('timeout')
                return direct
            if addr == 65 and case == 'status' and reads.count(65) == 2:
                return 4
        return read(name, addr, size)

    bus.read_register = reply
    bus.last_health -= 1 if case == 'stale' else 0.25
    if case in ('timeout', 'status'):
        with pytest.raises(RuntimeError, match='timeout|unsafe telemetry'):
            bus.read(monitor_temperature=True)
    else:
        bus.read(monitor_temperature=True)
        health = bus.health['shoulder_pan']
        assert health['temperature_raw'] == raw
        assert health['temperature'] == (33 if case == 'spike' else raw)
        if case == 'spike':
            assert len(logs) == 1 and 'isolated=True' in logs[0]
            assert reads.count(63) == 1 and reads.count(62) == 2
            # Cached telemetry never counts as another confirmation.
            bus.read(monitor_temperature=True)
            assert reads.count(62) == 2
            reads.clear()
            bus.last_health -= 0.25
            bus.read(monitor_temperature=True)
            assert bus.health['shoulder_pan']['temperature'] == raw
            assert 63 not in reads
    assert not writes
    bus.close()
