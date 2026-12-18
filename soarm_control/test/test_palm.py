"""RGB-D observations, post-wave gating and non-contact motion without ROS."""

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as Record

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from soarm_control.utils.palm import measure_palm, open_hand, palm_side
from soarm_control.utils.palm_reach import PalmReach, reach_goal
from soarm_control.utils.visual_servo import BoundedMotion
from soarm_control.utils.wrist_orientation import JOINTS

ROOT = Path(__file__).resolve().parents[2]


def test_depth_and_flip():
    depth = np.full((100, 160), 0.5)
    box = [80, 40, 40, 40]
    k = [200, 0, 79.5, 0, 200, 49.5]
    status, (x, y, z) = measure_palm(box, depth, k, False)
    assert status == 'ok'
    assert x > 0 and y > 0 and z == 0.5
    assert measure_palm(box, depth, k, True)[1] == pytest.approx((-x, -y, z))
    assert measure_palm([80, 65, 40, 40], depth, k, False) == ('clipped', None)
    assert measure_palm([80, 40, 10, 10], depth, k, False) == ('too_small', None)
    for value in (0, np.nan, 1.0):
        depth[:, :100] = value
        reason = 'unstable_depth' if value == 1 else 'no_depth'
        assert measure_palm(box, depth, k, False) == (reason, None)


def test_curled_finger_and_invalid_pose():
    points = np.zeros((21, 2))
    for i in [5, 9, 13, 17]:
        points[i : i + 4] = [[i * 3 - 27, -40 - 10 * j] for j in range(4)]
    assert open_hand(points)
    for sign, handedness in [(1, 0.04), (-1, 0.96)]:
        side = points * [sign, 1]
        assert palm_side(side, handedness) == 'ok'
        assert palm_side(side, 1 - handedness) == 'back_of_hand'
        assert palm_side(side, 0.5) == 'uncertain'
    points[8, 1] = -30
    assert not open_hand(points)
    points[8, 1] = np.nan
    assert not open_hand(points)


def observe(palm, ms, z=0.52, status='ok'):
    header = Record(frame_id='wrist_camera_sensor_optical_frame', stamp=Record(sec=10, nanosec=ms * 10**6))
    msg = Record(
        header=header, valid=status == 'ok', confidence=0.95, xyz=[0.01, 0.02, z], status=status, flipped=True
    )
    palm.observe(msg, ms / 1000, 10 + ms / 1000 + 0.03)


def test_different_frames_after_wave_and_stable_depth_required():
    palm = PalmReach(0, 10)
    for ms in (0, 100, 100, 200):
        observe(palm, ms)
    assert len(palm.samples) == 2
    observe(palm, 300, 0.8)
    assert not palm.samples
    for i, z in enumerate([0.29, 1.2, np.nan]):
        observe(palm, 400 + 100 * i, z)
    observe(palm, 700, status='not_offered')
    assert not palm.samples
    assert palm.advance(Record(positions={}, motion=None), 3.01, 13.01, 0.05) is None
    assert palm.result == 'wave_only'
    assert 'range=3' in palm.last_status and 'not_offered=1' in palm.last_status


def test_late_offer_needs_three_new_frames():
    palm = PalmReach(0, 10)
    driver = make_driver()
    for ms in (2000, 2100, 2200):
        observe(palm, ms)
        palm.advance(driver, ms / 1000, 10 + ms / 1000 + 0.03, 0.05)
        assert palm.phase == ('PalmWait' if ms < 2200 else 'PalmReach')


def make_driver():
    root = ET.parse(ROOT / 'config/so101_new_calib.urdf')

    def origin(n, field):
        return np.fromstring(root.find(f"joint[@name='{n}']/origin").get(field), sep=' ')

    start = dict(zip(JOINTS, [2091, 1469, 2339, 1582, 2048], strict=True))
    start['gripper'] = 2238
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    motion = BoundedMotion(joints, {n: (100, 4000) for n in start}, 0.2, 0.5, 200)
    motion.reset(start)
    driver = Record(
        motion=motion,
        positions=start,
        joints=joints,
        base_speed=0.2,
        mount=dict(optical_axis_in_gripper=[1, 0, 0], sensor_up_in_gripper=[0, 0, 1]),
        origins={n: origin(n, 'rpy') for n in JOINTS},
        link_offsets={n: origin(n, 'xyz') for n in [*JOINTS, 'gripper_frame_joint']},
        blocked_directions={},
    )
    return driver


def test_limited_wrist_redistributes_step_to_elbow():
    driver = make_driver()
    driver.positions.update(shoulder_pan=2581, shoulder_lift=1488, elbow_flex=2329, wrist_flex=1581)
    driver.motion.bounds['wrist_flex'] = (1572, 3890)
    driver.motion.reset(driver.positions)
    delta = reach_goal(driver, np.array([0.077, -0.068, 0.44]))
    assert -5 <= delta[2] <= 0
    assert -69 < delta[1] < -45


@pytest.mark.parametrize(
    'case', ['returned', 'hand_lost', 'unreachable', 'dropout', 'deadband', 'back_of_hand', 'late']
)
def test_reach(case):
    driver = make_driver()
    joints, start = driver.joints, driver.positions
    if case == 'unreachable':
        driver.blocked_directions = dict.fromkeys(joints, 2)
    palm = PalmReach(0, 10)
    excursion = 0
    for ms in range(50, 8000, 50):
        if ms % 100 == 0 and (case != 'hand_lost' or ms <= 600) and (case != 'late' or ms >= 2700):
            status = {'dropout': 'no_depth', 'back_of_hand': 'back_of_hand'}.get(case, 'ok')
            observe(palm, ms, status=status if ms == 600 else 'ok')
        goal = palm.advance(driver, ms / 1000, 10 + ms / 1000 + 0.03, 0.05)
        if goal:
            assert ms >= 300
            if case == 'dropout' and 600 <= ms < 700:
                assert goal == driver.positions
                assert not driver.motion.velocity.any()
            if case == 'deadband' and palm.phase == 'PalmReach':
                goal = dict(goal)
                goal['elbow_flex'] = min(start['elbow_flex'], goal['elbow_flex'] + 14)
            driver.positions = goal
            assert all(goal[n] == start[n] for n in start if n not in joints)
            excursion = max(excursion, *(abs(goal[n] - start[n]) for n in joints))
        if palm.result:
            break
    expected = {
        'dropout': 'returned',
        'deadband': 'returned',
        'back_of_hand': 'hand_lost',
        'late': 'returned',
    }.get(case, case)
    assert palm.result == expected
    if case == 'unreachable':
        assert excursion == 0
    else:
        assert 6 < excursion <= 4096 * math.radians(6) / math.tau
    if expected == 'returned':
        assert max(abs(driver.positions[n] - start[n]) for n in joints) <= 6


@pytest.mark.parametrize('case', ['recovered', 'silence', 'moved', 'invalid', 'reach_gap', 'return_gap'])
def test_camera_gap(case):
    driver, palm = make_driver(), PalmReach(0, 10)
    phase = {'reach_gap': 'PalmReach', 'return_gap': 'PalmReturn'}.get(case, 'PalmPause')
    gap = None
    for ms in range(50, 7500, 50):
        if gap is None and palm.phase == phase:
            gap = ms
            stopped = dict(driver.positions)
        elapsed = ms - gap if gap else None
        if gap is None or (elapsed >= 400 and case != 'silence'):
            if ms % 100 == 0:
                z = 0.6 if gap and case == 'moved' else 0.52
                status = 'absent' if gap and case == 'invalid' else 'ok'
                observe(palm, ms, z=z, status=status)
                if gap:
                    observe(palm, ms, z=z, status=status)  # duplicates must not count
        goal = palm.advance(driver, ms / 1000, 10 + ms / 1000 + 0.03, 0.05)
        if goal:
            driver.positions = goal
        if gap and phase == 'PalmPause' and (case != 'recovered' or elapsed < 600):
            assert driver.positions == stopped
            assert palm.phase == 'PalmPause'
        if palm.result:
            break
    assert gap is not None
    assert palm.result == ('returned' if case == 'recovered' else 'hand_lost')
