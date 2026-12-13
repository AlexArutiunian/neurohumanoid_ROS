import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from soarm_control.utils.visual_servo import BoundedMotion, angular_velocity, camera_basis
from soarm_control.utils.wrist_orientation import JOINTS, wrist_rotation


def test_jacobian_reduces_bearing_error_for_both_camera_orientations():
    root = ET.parse(Path(__file__).resolve().parents[2] / 'config/so101_new_calib.urdf')
    origins = {n: list(map(float, root.find(f"joint[@name='{n}']/origin").get('rpy').split())) for n in JOINTS}
    mount = dict(optical_axis_in_gripper=[1, 0, 0], sensor_up_in_gripper=[0, 0, 1])
    for pitch in [-600, 600]:
        raw = {n: 2048 for n in JOINTS}
        raw['wrist_flex'] += pitch
        for ray in [[0.2, 0.1], [-0.2, -0.15]]:
            camera = wrist_rotation(raw, origins) @ camera_basis(mount)
            world_ray = camera @ np.array([*ray, 1])
            joints = ['shoulder_pan', 'wrist_flex']
            velocity = angular_velocity(raw, origins, mount, ray, joints)
            shifted = dict(raw)
            for i, n in enumerate(joints):
                shifted[n] += velocity[i] * 0.05 * 4096 / (2 * math.pi)
            new_ray = (wrist_rotation(shifted, origins) @ camera_basis(mount)).T @ world_ray
            assert np.linalg.norm(new_ray[:2] / new_ray[2]) < np.linalg.norm(ray)


def controller():
    bounds = {n: (100, 4000) for n in JOINTS + ['gripper']}
    result = BoundedMotion(['shoulder_pan', 'wrist_flex'], bounds, 0.05, 0.1, 50)
    pose = {n: 2048 for n in bounds}
    result.reset(pose)
    return result, pose


def test_excursion_acceleration_and_fixed_joints():
    c, measured = controller()
    initial = dict(measured)
    first = c.step(np.array([100.0, -100.0]), measured, 0.05)
    assert abs(first['shoulder_pan'] - 2048) <= 0.1 * 0.05 * 0.05 * 4096 / (2 * math.pi) + 1e-8
    for _ in range(200):
        measured = c.step(np.array([100.0, -100.0]), measured, 0.05)
    assert measured['shoulder_pan'] == 2098
    assert measured['wrist_flex'] == 1998
    for n in set(initial) - set(c.joints):
        assert measured[n] == initial[n]


def test_blocked_joint_never_builds_distant_target_and_watchdog_holds():
    c, measured = controller()
    for _ in range(100):
        goal = c.step(np.array([1.0, 1.0]), measured, 0.05)
    assert max(abs(goal[n] - measured[n]) for n in c.joints) < 12
    assert c.step(np.array([1.0, 1.0]), measured, 1.0) == measured
    assert np.all(c.velocity == 0)


def test_enable_rejects_pose_outside_limits():
    c, measured = controller()
    measured['shoulder_lift'] = 99
    with pytest.raises(ValueError):
        c.reset(measured)


def test_operating_range_does_not_stop_at_session_anchor():
    bounds = {n: (100, 4000) for n in JOINTS + ['gripper']}
    c = BoundedMotion(['shoulder_pan', 'wrist_flex'], bounds, 0.05, 0.1, None)
    pose = {n: 2048 for n in bounds}
    c.reset(pose)
    for _ in range(200):
        pose = c.step(np.array([0.05, 0.0]), pose, 0.05)
    assert pose['shoulder_pan'] > 2300
    assert c.limited == []
    for _ in range(200):
        pose = c.step(np.array([-0.05, 0.0]), pose, 0.05)
    assert pose['shoulder_pan'] < 2100


def test_operating_limit_is_reported_and_allows_reverse_direction():
    bounds = {n: (100, 4000) for n in JOINTS + ['gripper']}
    bounds['shoulder_pan'] = (2040, 2050)
    c = BoundedMotion(['shoulder_pan', 'wrist_flex'], bounds, 0.05, 0.1, None)
    pose = {n: 2048 for n in bounds}
    c.reset(pose)
    for _ in range(50):
        pose = c.step(np.array([0.05, 0.0]), pose, 0.05)
    assert pose['shoulder_pan'] == 2050 and c.limited == ['shoulder_pan']
    for _ in range(10):
        pose = c.step(np.array([-0.05, 0.0]), pose, 0.05)
    assert pose['shoulder_pan'] < 2050 and c.limited == []


def kinematics():
    root = ET.parse(Path(__file__).resolve().parents[2] / 'config/so101_new_calib.urdf')
    origins = {n: list(map(float, root.find(f"joint[@name='{n}']/origin").get('rpy').split())) for n in JOINTS}
    mount = dict(optical_axis_in_gripper=[1, 0, 0], sensor_up_in_gripper=[0, 0, 1])
    return origins, mount


def test_elbow_and_wrist_both_help_vertical_centering():
    origins, mount = kinematics()
    raw = {n: 2048 for n in JOINTS}
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    ray = [0.0, 0.2]
    velocity = angular_velocity(raw, origins, mount, ray, joints)
    assert abs(velocity[1]) > 0.01 and abs(velocity[2]) > 0.01
    camera = wrist_rotation(raw, origins) @ camera_basis(mount)
    world = camera @ np.array([*ray, 1.0])
    shifted = dict(raw)
    for i, n in enumerate(joints):
        shifted[n] += velocity[i] * 0.05 * 4096 / (2 * math.pi)
    projected = (wrist_rotation(shifted, origins) @ camera_basis(mount)).T @ world
    assert abs(projected[1] / projected[2]) < 0.2


def test_elbow_takes_over_when_wrist_cannot_move_outwards():
    origins, mount = kinematics()
    raw = {n: 2048 for n in JOINTS}
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    ray = [0.0, 0.2]
    original = angular_velocity(raw, origins, mount, ray, joints)
    bounds = {n: (100, 4000) for n in joints}
    bounds['wrist_flex'] = (2048, 4000) if original[2] < 0 else (100, 2048)
    velocity, blocked = angular_velocity(raw, origins, mount, ray, joints, bounds=bounds, return_blocked=True)
    assert velocity[2] == 0 and 'wrist_flex' in blocked
    assert abs(velocity[1]) > abs(original[1])
    assert np.sign(velocity[1]) == np.sign(original[1])


def test_three_joint_closed_loop_converges_with_wrist_blocked():
    origins, mount = kinematics()
    raw = {n: 2048.0 for n in JOINTS}
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    initial = np.array([0.15, 0.18, 1.0])
    world = (wrist_rotation(raw, origins) @ camera_basis(mount)) @ initial
    first = angular_velocity(raw, origins, mount, initial[:2], joints)
    bounds = {n: (100, 4000) for n in joints}
    bounds['wrist_flex'] = (2048, 4000) if first[2] < 0 else (100, 2048)
    for _ in range(500):
        projected = (wrist_rotation(raw, origins) @ camera_basis(mount)).T @ world
        ray = projected[:2] / projected[2]
        v = angular_velocity(raw, origins, mount, ray, joints, bounds=bounds, max_speed=0.05)
        for i, n in enumerate(joints):
            raw[n] = float(np.clip(raw[n] + v[i] * 0.05 * 4096 / (2 * math.pi), *bounds[n]))
    assert np.linalg.norm(ray) * 600 < 6


@pytest.mark.parametrize('joint', ['elbow_flex', 'wrist_flex'])
@pytest.mark.parametrize('boundary', ['lower', 'upper'])
def test_limit_blocks_only_outward_velocity_not_reverse(joint, boundary):
    origins, mount = kinematics()
    raw = {n: 2048 for n in JOINTS}
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    idx = joints.index(joint)
    bounds = {n: (100, 4000) for n in joints}
    bounds[joint] = (2048, 4000) if boundary == 'lower' else (100, 2048)
    rays = [[0.0, 0.2], [0.0, -0.2]]
    checked_inward = checked_outward = False
    for ray in rays:
        baseline = angular_velocity(raw, origins, mount, ray, joints)
        wanted = baseline[idx]
        v, blocked = angular_velocity(raw, origins, mount, ray, joints, bounds=bounds, return_blocked=True)
        outward = wanted < 0 if boundary == 'lower' else wanted > 0
        if outward:
            assert v[idx] == 0 and joint in blocked
            checked_outward = True
        else:
            assert v[idx] * wanted > 0 and joint not in blocked
            checked_inward = True
    assert checked_inward and checked_outward


def test_motion_can_leave_lower_boundary_immediately():
    bounds = {n: (100, 4000) for n in JOINTS + ['gripper']}
    bounds['wrist_flex'] = (2048, 4000)
    c = BoundedMotion(['shoulder_pan', 'wrist_flex'], bounds, 0.05, 0.1, None)
    pose = {n: 2048 for n in bounds}
    c.reset(pose)
    result = c.step(np.array([0.0, 0.05]), pose, 0.05)
    assert result['wrist_flex'] > 2048 and c.limited == []


def test_command_at_boundary_is_saturated_even_when_encoder_settles_short():
    origins, mount = kinematics()
    raw = {n: 2048 for n in JOINTS}
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    ray = [0.0, 0.2]
    baseline = angular_velocity(raw, origins, mount, ray, joints)
    lower_case = baseline[2] < 0
    bounds = {n: (100, 4000) for n in joints}
    bounds['wrist_flex'] = (2040, 4000) if lower_case else (100, 2056)
    commanded = dict(raw)
    commanded['wrist_flex'] = 2040 if lower_case else 2056
    v, blocked = angular_velocity(
        raw, origins, mount, ray, joints, bounds=bounds, commanded=commanded, return_blocked=True
    )
    assert v[2] == 0 and 'wrist_flex' in blocked
    assert abs(v[1]) > abs(baseline[1])
    # Reverse motion from the same boundary remains permitted.
    v_reverse, blocked_reverse = angular_velocity(
        raw, origins, mount, [0.0, -0.2], joints, bounds=bounds, commanded=commanded, return_blocked=True
    )
    assert v_reverse[2] * baseline[2] < 0
    assert 'wrist_flex' not in blocked_reverse


def test_unresponsive_direction_is_excluded_but_reverse_remains_available():
    origins, mount = kinematics()
    raw = {n: 2048 for n in JOINTS}
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    bounds = {n: (100, 4000) for n in joints}
    ray = [0.0, 0.2]
    base = angular_velocity(raw, origins, mount, ray, joints)
    blocked = {'elbow_flex': float(np.sign(base[1]))}
    v, names = angular_velocity(
        raw, origins, mount, ray, joints, bounds=bounds, blocked_directions=blocked, return_blocked=True
    )
    assert v[1] == 0 and 'elbow_flex' in names and abs(v[2]) > abs(base[2])
    reverse = angular_velocity(raw, origins, mount, [0.0, -0.2], joints, bounds=bounds, blocked_directions=blocked)
    assert reverse[1] * blocked['elbow_flex'] < 0


def test_following_budget_includes_the_next_trajectory_step():
    bounds = {n: (100, 4000) for n in JOINTS + ['gripper']}
    c = BoundedMotion(['shoulder_pan', 'wrist_flex'], bounds, 0.14, 0.28, None, max_following_error_ticks=51.0)
    pose = {n: 2048 for n in bounds}
    c.reset(pose)
    for _ in range(200):
        goal = c.step(np.array([0.14, -0.14]), pose, 0.05)
        assert max(abs(goal[n] - pose[n]) for n in c.joints) <= 51


def test_streamed_trajectory_overcomes_finite_reversal_deadzone_without_large_jump():
    origins, mount = kinematics()
    joints = ['shoulder_pan', 'elbow_flex', 'wrist_flex']
    raw = dict(zip(JOINTS, [2400.0, 1600.0, 2300.0, 1580.0, 2050.0], strict=True))
    raw['gripper'] = 2200.0
    bounds = {n: (100, 4000) for n in raw}
    bounds['wrist_flex'] = (1572, 3890)
    m = BoundedMotion(joints, bounds, 0.14, 0.28, None, max_following_error_ticks=51.0)
    m.reset(raw)
    # Wrist cannot provide the requested pitch; elbow has finite breakaway
    # displacement, like a position servo that does not respond to tiny goals.
    ray = np.array([0.15, -0.12, 1.0])
    world = (wrist_rotation(raw, origins) @ camera_basis(mount)) @ ray
    moving = False
    initial = raw['elbow_flex']
    for _ in range(600):
        projected = (wrist_rotation(raw, origins) @ camera_basis(mount)).T @ world
        error = projected[:2] / projected[2]
        if max(abs(error)) * 600 <= 6:
            m.stop(raw)
            break
        v = angular_velocity(raw, origins, mount, error, joints, bounds=bounds, commanded=m.goal, max_speed=0.14)
        goal = m.step(v, raw, 0.05)
        assert max(abs(goal[n] - raw[n]) for n in joints) <= 51.000001
        for name in joints:
            diff = goal[name] - raw[name]
            if name == 'elbow_flex':
                if abs(diff) > 26:
                    moving = True
                if abs(diff) < 1:
                    moving = False
                if not moving:
                    continue
            raw[name] += float(np.clip(diff, -9, 9))
    assert abs(raw['elbow_flex'] - initial) > 26
    assert np.linalg.norm(error) * 600 < 10


def test_repeated_holds_do_not_rebase_fixed_joint_targets():
    c, pose = controller()
    anchor = dict(c.anchor)
    measured = dict(pose)
    for _ in range(20):
        measured['shoulder_lift'] -= 1
        measured['wrist_roll'] += 0.1
        c.stop(measured)
        assert c.goal['shoulder_lift'] == anchor['shoulder_lift']
        assert c.goal['wrist_roll'] == anchor['wrist_roll']
        assert c.anchor == anchor
