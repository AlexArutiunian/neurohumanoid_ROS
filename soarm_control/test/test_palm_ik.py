"""Simulated joints and synthetic stationary target. Never enable hardware."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace as Record

import numpy as np
import pytest
from test_palm import make_driver

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from soarm_control.utils.palm_ik import ARM, MIN_GAP, TICKS, PalmIK, camera_basis, forward
from soarm_control.utils.palm_reach import PalmReach
from tools.calibrate_palm import camera_matrix, fit, main


def arm():
    d = make_driver()
    d.positions.update(shoulder_pan=2619, shoulder_lift=1471, elbow_flex=2320, wrist_flex=1585, wrist_roll=2043)
    d.motion.bounds.update(dict(zip(ARM, [(713, 3407), (1419, 3765), (504, 2673), (1572, 3890)], strict=True)))
    d.motion.reset(d.positions)
    d.urdf_bounds = dict(d.motion.bounds)
    d.palm_profile = dict(d.mount, tip_in_camera_m=[0.025, -0.03, 0.095])
    return d


def calibration_data():
    d = arm()
    tip = d.link_offsets['gripper_frame_joint']
    x = camera_basis(d.mount)
    origin = tip - x @ d.palm_profile['tip_in_camera_m']
    samples = []
    rng = np.random.default_rng(42)
    for _ in range(14):
        g, p, _ = forward(d, {n: q + rng.uniform(-180, 180) for n, q in d.positions.items()})
        c = (g @ x).T
        samples.append((g, p, c, c @ (np.array([0.3, 0.15, 0.4]) - p - g @ origin) / 0.18))
    return d, tip, samples


def test_hand_eye_scale_and_pose(tmp_path, monkeypatch):
    d, tip, samples = calibration_data()
    x = camera_basis(d.mount)
    profile = fit(samples, tip)
    assert profile['marker_size_m'] == pytest.approx(0.18)
    assert profile['tip_in_camera_m'] == pytest.approx(d.palm_profile['tip_in_camera_m'])
    assert camera_basis(profile) == pytest.approx(x)
    with pytest.raises(ValueError):
        fit(samples[:1] * 9, tip)
    source, output = tmp_path / 'samples.json', tmp_path / 'checked.json'
    monkeypatch.setattr(sys, 'argv', ['calibrate_palm', '--samples', str(source), '--output', str(output)])
    source.write_text(json.dumps(samples, default=lambda v: v.tolist()))
    main()
    assert json.loads(output.read_text()) == profile
    output.unlink()
    samples[-1][-1][0] += 0.4
    source.write_text(json.dumps(samples, default=lambda v: v.tolist()))
    with pytest.raises(SystemExit, match='Профиль отклонён'):
        main()
    assert not output.exists()
    with pytest.raises(ValueError):
        fit(samples, tip)


def test_measured_marker_size():
    d, tip, samples = calibration_data()
    profile = fit(samples, tip, 180)
    assert profile['marker_size_m'] == 0.18
    assert profile['tip_in_camera_m'] == pytest.approx(d.palm_profile['tip_in_camera_m'])
    for size in (0, np.nan, 650, 400):
        with pytest.raises(ValueError):
            fit(samples, tip, size)


def test_distant_poses_checked_even_if_first_pose_is_good():
    _, tip, samples = calibration_data()
    for i, sign in ((3, 1), (6, -1)):
        a = np.radians(2 * sign)
        rot = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
        g, p, c, t = samples[i]
        samples[i] = g, p, c @ rot, t
    for series in (samples, samples[::-1], samples[3:] + samples[:3]):
        with pytest.raises(ValueError, match='позы'):
            fit(series, tip, 180)


def test_limited_plan_and_invalid_geometry():
    d = arm()
    with pytest.raises(ValueError):
        PalmIK(d, dict(d.palm_profile, tip_in_camera_m=[np.nan, 0, 0]))
    k = PalmIK(d, d.palm_profile)
    near = k.plan(np.array([0, 0, 0.4]))
    far = k.plan(np.array([0, 0, 0.5]))
    assert 0 < np.linalg.norm(near) < np.linalg.norm(far)
    assert 0.06 < k.distance - k.remaining <= 0.10
    assert k.remaining >= MIN_GAP and abs(far[1]) > 5
    assert k.plan(k.tip_camera + [0, 0, 0.1]) is None
    d.blocked_directions = dict.fromkeys(ARM, 2)
    assert k.plan(np.array([0, 0, 0.5])) is None


@pytest.mark.parametrize('case', ['out_and_back', 'moved', 'dropout', 'lost'])
def test_four_axis_tracking_of_stationary_world_target(case):
    d = arm()
    ik = PalmIK(d, d.palm_profile)
    palm = PalmReach(0, 10)
    home = dict(d.positions)
    start_tip = ik.pose(home)[0]
    target = ik.world(home, np.array([0, 0, 0.5]))
    approach = 0
    for ms in range(50, 14000, 50):
        t = ms / 1000
        tip, basis, _ = ik.pose(d.positions)
        xyz = basis.T @ (target - tip) + ik.tip_camera
        if ms % 100 == 0 and (case != 'lost' or ms < 1100):
            if case == 'moved' and ms >= 1100:
                xyz[0] += 0.12
            lost = case == 'dropout' and ms == 1100
            msg = Record(
                header=Record(
                    frame_id='wrist_camera_sensor_optical_frame',
                    stamp=Record(sec=10 + ms // 1000, nanosec=ms % 1000 * 10**6),
                ),
                valid=not lost,
                confidence=0.93,
                status='absent' if lost else 'ok',
                xyz=xyz,
                flipped=True,
            )
            palm.observe(msg, t, 10 + t + 0.05)
        goal = palm.advance(d, t, 10 + t + 0.05, 0.05)
        if goal:
            assert goal['wrist_roll'] == home['wrist_roll'] and goal['gripper'] == home['gripper']
            for n in ARM:
                assert ik.bounds[n][0] <= goal[n] <= ik.bounds[n][1]
                assert abs(goal[n] - home[n]) <= np.radians(12) * TICKS + 0.001
                assert abs(goal[n] - d.positions[n]) <= np.radians(4) * TICKS * 0.05 + 0.001
            d.positions = goal
        approach = max(approach, np.linalg.norm(start_tip - tip))
        if palm.result:
            break
    if case in ('out_and_back', 'dropout'):
        assert palm.result == 'returned'
        assert 0.06 < approach <= 0.10
        assert max(abs(d.positions[n] - home[n]) for n in ARM) <= 6
    else:
        assert palm.result == ('hand_lost' if case == 'lost' else 'palm_moved')
        assert t < 1.5


def test_parallel_optical_axis_and_unreachable_palm():
    d = arm()
    d.palm_profile.update(optical_axis_in_gripper=[0, 0, -1], sensor_up_in_gripper=[1, 0, 0])
    k = PalmIK(d, d.palm_profile)
    delta = k.plan(np.array([0, 0, 0.5]))
    assert delta is not None
    assert 0 < k.min_gap <= k.remaining < k.distance
    assert delta[1] > 0


def test_preview_matches_sensor_pixel_centres():
    info = Record(width=640, height=360, k=[500.0, 0, 319.5, 0, 510.0, 179.5, 0, 0, 1])
    k = camera_matrix(info, (1080, 1920))
    np.testing.assert_allclose(k, [[1500, 0, 959.5], [0, 1530, 539.5], [0, 0, 1]])
    with pytest.raises(ValueError):
        camera_matrix(info, (480, 640))
