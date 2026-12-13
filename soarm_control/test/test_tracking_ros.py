"""ROS tests with simulated telemetry and a mocked camera; never open hardware."""

import json
import sys
import time
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('soarm_interfaces.msg')
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import SetBool

from soarm_control.nodes.camera_node import CameraNode
from soarm_control.nodes.loco_tracker_node import LocoTrackerNode
from soarm_control.nodes.motor_driver_node import MotorDriverNode
from soarm_control.utils.wrist_orientation import JOINTS
from soarm_interfaces.msg import FaceTarget
from soarm_interfaces.srv import GetSnapshot, ReserveArm


@pytest.fixture
def context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def driver(context, tmp_path, request):
    calibration = {
        n: dict(id=i + 1, range_min=100, range_max=4000, homing_offset=0)
        for i, n in enumerate(JOINTS + ['gripper'])
    }
    cal = tmp_path / 'cal.json'
    cal.write_text(json.dumps(calibration))
    mount = tmp_path / 'mount.json'
    mount.write_text(json.dumps(dict(optical_axis_in_gripper=[1, 0, 0], sensor_up_in_gripper=[0, 0, 1])))
    # Node reads these overrides via its parameter declarations.
    original_init = rclpy.node.Node.__init__

    def init(node, *args, **kwargs):
        kwargs['parameter_overrides'] = [
            Parameter('calibration_file', value=str(cal)),
            Parameter('mount_file', value=str(mount)),
        ]
        for name, value in getattr(request, 'param', {}).items():
            kwargs['parameter_overrides'].append(Parameter(name, value=value))
        return original_init(node, *args, **kwargs)

    with (
        patch.object(rclpy.node.Node, '__init__', init),
        patch('soarm_control.nodes.motor_driver_node.ServoBus', side_effect=AssertionError('Hardware opened')),
    ):
        node = MotorDriverNode()
    info = CameraInfo()
    info.header.frame_id = 'wrist_camera_sensor_optical_frame'
    info.width, info.height = 640, 480
    info.k = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
    info.d = [0.0] * 5
    # Standalone nodes. Deliver ROS messages synchronously for deterministic ticks.
    node.peer = LocoTrackerNode() if node.with_tracker else None
    if node.peer:
        node.peer.on_info(info)
        node.peer.commands = MagicMock()
        exchange(node)
    yield node
    if node.peer:
        node.peer.destroy_node()
    node.destroy_node()


def exchange(node):
    if node.peer:
        node.reply = None
        node.peer.on_state(node.tracking_state())
        node.on_command(node.peer.commands.publish.call_args.args[0])


def enable(node):
    req = SetBool.Request()
    req.data = True
    response = node.set_enabled(req, SetBool.Response())
    assert response.success, response.message
    exchange(node)


def face(node, offset=0.0):
    m = FaceTarget()
    m.valid = True
    m.confidence = 0.95
    m.header.frame_id = 'wrist_camera_sensor_optical_frame'
    nanos = node.get_clock().now().nanoseconds - round(offset * 1e9)
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(nanos, 10**9)
    m.sensor_x, m.sensor_y = 420.0, 280.0
    m.image_width, m.image_height = 640, 480
    return m


def tick(node):
    exchange(node)
    node.last_tick = time.monotonic() - 0.05
    node.tick()


def test_disabled_node_does_not_follow_and_reacquires_three_frames(driver):
    before = dict(driver.positions)
    for i in range(3):
        driver.peer.on_target(face(driver, 0.02 - i * 0.005))
    tick(driver)
    assert driver.positions == before and not driver.enabled
    enable(driver)
    driver.peer.on_target(face(driver, 0.01))
    tick(driver)
    assert driver.positions == before
    driver.peer.on_target(face(driver, 0.005))
    driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'tracking'
    assert driver.positions != before
    for n in set(before) - set(driver.joints):
        assert driver.positions[n] == before[n]


def test_lost_face_holds_and_replay_cannot_refresh(driver):
    enable(driver)
    for i in range(3):
        driver.peer.on_target(face(driver, 0.02 - i * 0.005))
    tick(driver)
    assert driver.mode == 'tracking'
    original = driver.peer.target
    driver.peer.on_target(original[0])
    assert driver.peer.target == original
    driver.peer.target = (original[0], time.monotonic() - 1, original[2])
    before = dict(driver.positions)
    tick(driver)
    assert driver.mode == 'holding' and driver.positions == before
    assert driver.peer.target is None


def test_watchdog_fault_latches_and_dry_run_never_claims_physical_reservation(driver):
    enable(driver)
    driver.last_tick = time.monotonic() - 1
    driver.tick()
    assert driver.fault and not driver.enabled
    req = ReserveArm.Request()
    req.acquire = True
    req.reservation_id = 'test'
    assert not driver.reserve(req, ReserveArm.Response()).success
    req = SetBool.Request()
    req.data = True
    assert not driver.set_enabled(req, SetBool.Response()).success


def test_camera_recovers_after_disconnect_without_stale_snapshot(context):
    first, second = MagicMock(), MagicMock()
    frame = np.zeros((480, 640, 3), np.uint8)
    first.read.side_effect = [(True, frame), (False, None)]
    second.read.return_value = (True, frame)
    with patch('soarm_control.nodes.camera_node.cv2.VideoCapture', side_effect=[first, second]):
        camera = CameraNode()
        try:
            camera.read_frame()
            camera.read_frame()
            assert camera.snapshot(GetSnapshot.Request(), GetSnapshot.Response()).success
            camera.read_frame()
            assert camera.latest is None
            assert not camera.snapshot(GetSnapshot.Request(), GetSnapshot.Response()).success
            camera.next_connect = 0
            camera.read_frame()
            camera.read_frame()
            assert camera.snapshot(GetSnapshot.Request(), GetSnapshot.Response()).success
            assert not camera.failed
        finally:
            camera.destroy_node()


def test_realsense_reconnect_pins_original_device(context, monkeypatch):
    from types import SimpleNamespace

    device = MagicMock()
    device.get_info.return_value = 'test-camera'
    rs_context = MagicMock()
    rs_context.query_devices.return_value = [device]
    configs = [MagicMock(), MagicMock()]
    pipes = [MagicMock(), MagicMock()]
    intr = SimpleNamespace(width=640, height=480, fx=600.0, fy=600.0, ppx=320.0, ppy=240.0, coeffs=[0.0] * 5)
    for pipe in pipes:
        pipe.start.return_value.get_stream.return_value.as_video_stream_profile.return_value.get_intrinsics.return_value = intr
    frames = MagicMock()
    frames.get_color_frame.return_value.get_data.return_value = np.zeros((480, 640, 3), np.uint8)
    pipes[0].poll_for_frames.return_value = False
    pipes[1].poll_for_frames.return_value = frames
    rs = SimpleNamespace(
        context=MagicMock(return_value=rs_context),
        pipeline=MagicMock(side_effect=pipes),
        config=MagicMock(side_effect=configs),
        camera_info=SimpleNamespace(serial_number=1),
        stream=SimpleNamespace(color=1),
        format=SimpleNamespace(bgr8=1),
    )
    monkeypatch.setitem(sys.modules, 'pyrealsense2', rs)
    original_init = rclpy.node.Node.__init__

    def init(node, *args, **kwargs):
        kwargs['parameter_overrides'] = [Parameter('backend', value='realsense')]
        return original_init(node, *args, **kwargs)

    with patch.object(rclpy.node.Node, '__init__', init):
        camera = CameraNode()
    try:
        camera.read_frame()
        camera.last_frame = time.monotonic() - 2
        camera.read_frame()
        assert camera.pipeline is None and camera.latest is None
        camera.next_connect = 0
        camera.read_frame()
        camera.read_frame()
        assert camera.latest is not None
        for cfg in configs:
            cfg.enable_device.assert_called_once_with('test-camera')
        assert rs.context.call_count == 1
    finally:
        camera.destroy_node()


@pytest.mark.parametrize('angle,expected', [(0, (120.0, 230.0)), (180, (519.0, 249.0))])
def test_face_target_coordinates_are_sensor_pixels(context, tmp_path, angle, expected):
    from array import array

    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    from soarm_control.nodes.face_detector_node import FaceDetectorNode

    model = tmp_path / 'mock.onnx'
    model.write_text('mock')
    backend = MagicMock()
    row = np.array([100.0, 200.0, 40.0, 60.0, *([0.0] * 10), 0.95], dtype=np.float32)
    backend.detect.return_value = (None, np.array([row]))
    original_init = rclpy.node.Node.__init__

    def init(node, *args, **kwargs):
        kwargs['parameter_overrides'] = [Parameter('model', value=str(model))]
        return original_init(node, *args, **kwargs)

    with (
        patch.object(rclpy.node.Node, '__init__', init),
        patch('soarm_control.nodes.face_detector_node.cv2.FaceDetectorYN.create', return_value=backend),
    ):
        detector = FaceDetectorNode()
    try:
        detector.target_publisher = MagicMock()
        detector.on_orientation(String(data='{"fresh":true}'))
        msg = Image()
        msg.height, msg.width = 480, 640
        msg.step = 640 * 3
        msg.encoding = 'bgr8'
        msg.header.stamp = detector.get_clock().now().to_msg()
        msg.header.frame_id = f'wrist_camera_display_rot{angle}_optical_frame'
        msg.data = array('B', bytes(480 * 640 * 3))
        detector.on_frame(msg)
        target = detector.target_publisher.publish.call_args[0][0]
        assert target.valid
        assert (target.sensor_x, target.sensor_y) == expected
        assert msg.header.frame_id == f'wrist_camera_display_rot{angle}_optical_frame'
        assert target.header.frame_id == 'wrist_camera_sensor_optical_frame'
        detector.last = 0
        backend.detect.return_value = (None, None)
        detector.on_frame(msg)
        miss = detector.target_publisher.publish.call_args[0][0]
        assert not miss.valid and not miss.sensor_fault
        detector.last = 0
        detector.orientation_received -= 2
        detector.on_frame(msg)
        assert detector.target_publisher.publish.call_args[0][0].sensor_fault
        detector.last = 0
        msg.step -= 1
        detector.target_publisher.publish.reset_mock()
        detector.on_frame(msg)
        detector.target_publisher.publish.assert_not_called()
    finally:
        detector.destroy_node()


@pytest.mark.parametrize(
    'driver', [{'tracking_joints': ['shoulder_pan', 'elbow_flex', 'wrist_flex']}], indirect=True
)
def test_three_joint_node_moves_elbow_and_wrist_but_preserves_other_joints(driver):
    enable(driver)
    before = dict(driver.positions)
    for i in range(3):
        driver.peer.on_target(face(driver, 0.02 - i * 0.005))
    tick(driver)
    assert driver.mode == 'tracking'
    assert driver.positions['elbow_flex'] != before['elbow_flex']
    assert driver.positions['wrist_flex'] != before['wrist_flex']
    for name in ['shoulder_lift', 'wrist_roll', 'gripper']:
        assert driver.positions[name] == before[name]


def test_exact_image_center_and_restart_hysteresis(driver):
    enable(driver)
    before = dict(driver.positions)
    for i in range(3):
        target = face(driver, 0.02 - i * 0.005)
        target.sensor_x = 319.5
        target.sensor_y = 239.5
        driver.peer.on_target(target)
    tick(driver)
    assert driver.mode == 'centered' and driver.positions == before
    target = face(driver)
    target.sensor_x = 326.5
    target.sensor_y = 239.5
    driver.peer.on_target(target)
    tick(driver)
    assert driver.mode == 'centered' and driver.positions == before
    target = face(driver)
    target.sensor_x = 332.5
    target.sensor_y = 239.5
    driver.peer.on_target(target)
    tick(driver)
    assert driver.mode == 'tracking' and driver.positions != before


def test_encoder_progress_watchdog_reports_command_without_motion(driver):
    enable(driver)
    name = 'wrist_flex'
    goal = dict(driver.positions)
    goal[name] -= 40
    driver.command_velocity = {name: -1.0}
    driver.check_progress(goal, 10.0)
    driver.check_progress(goal, 11.1)
    assert name in driver.no_progress
    driver.check_progress(goal, 13.1)
    assert driver.enabled and not driver.fault
    assert driver.blocked_directions[name] == -1
    assert driver.motion.goal[name] == driver.positions[name]


def test_encoder_progress_watchdog_accepts_slow_measured_motion(driver):
    enable(driver)
    name = 'wrist_flex'
    driver.command_velocity = {name: -1.0}
    for i in range(10):
        driver.positions[name] -= 2
        goal = dict(driver.positions)
        goal[name] -= 40
        driver.check_progress(goal, float(i))
    assert not driver.no_progress


@pytest.mark.parametrize(
    'driver', [{'tracking_joints': ['shoulder_pan', 'elbow_flex', 'wrist_flex']}], indirect=True
)
def test_settled_boundary_does_not_trip_watchdog_while_elbow_can_correct(driver):
    from soarm_control.utils.visual_servo import angular_velocity

    enable(driver)
    name = 'wrist_flex'
    driver.bounds[name] = (driver.positions[name] - 8, 3900)
    goal = dict(driver.positions)
    goal[name] = driver.bounds[name][0]
    first = angular_velocity(driver.positions, driver.origins, driver.mount, [0.0, 0.2], driver.joints)
    ray = [0.0, 0.2] if first[2] < 0 else [0.0, -0.2]
    velocity, blocked = angular_velocity(
        driver.positions,
        driver.origins,
        driver.mount,
        ray,
        driver.joints,
        bounds=driver.bounds,
        commanded=goal,
        return_blocked=True,
    )
    assert name in blocked and velocity[2] == 0 and abs(velocity[1]) > 0
    driver.command_velocity = {n: float(np.degrees(v)) for n, v in zip(driver.joints, velocity, strict=True)}
    for t in range(10):
        driver.check_progress(goal, float(t))
    assert not driver.no_progress and not driver.fault


def see_edge(driver):
    driver.positions.update(shoulder_lift=1568, elbow_flex=2295, wrist_flex=1584)
    enable(driver)
    for i in range(3):
        msg = face(driver, 0.02 - i * 0.005)
        msg.sensor_x = 560.0
        driver.peer.on_target(msg)


@pytest.mark.parametrize('x', [160.0, 320.0, 460.0])
def test_occlusion_stops_and_never_uses_last_pan_command(driver, x):
    enable(driver)
    for _ in range(3):
        msg = face(driver)
        msg.sensor_x, msg.sensor_y = x, 240.0
        driver.peer.on_target(msg)
    tick(driver)
    before = dict(driver.positions)
    driver.peer.target_motion.velocity[:] = [0.6, 0.2, 0.1]
    jump = face(driver)
    jump.sensor_x = 630.0
    driver.peer.on_target(jump)
    for _ in range(30):
        lost = face(driver)
        lost.valid = False
        driver.peer.on_target(lost)
        tick(driver)
        assert driver.mode == 'holding' and driver.positions == before
    assert driver.peer.loss_event['reason'] == 'occluded' and driver.peer.search.started is None
    for _ in range(3):
        driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'tracking'


def test_lost_face_predicts_briefly_but_camera_dropout_stops(driver):
    see_edge(driver)
    tick(driver)
    lost = face(driver)
    lost.valid = False
    driver.peer.on_target(lost)
    tick(driver)
    assert driver.mode == 'predicting' and not driver.fault
    driver.peer.last_frame_time = time.monotonic() - 1
    before = dict(driver.positions)
    tick(driver)
    assert driver.mode == 'holding' and driver.positions == before


def test_prediction_expires_without_inventing_a_new_face(driver):
    see_edge(driver)
    lost = face(driver)
    lost.valid = False
    driver.peer.on_target(lost)
    driver.peer.target_motion.received = time.monotonic() - 2
    tick(driver)
    assert driver.mode == 'searching' and not driver.fault
    assert driver.peer.target is None and driver.peer.stable_targets == 0


def test_search_holds_vertical_axes_and_cancels_on_camera_dropout(driver):
    see_edge(driver)
    lost = face(driver)
    lost.valid = False
    driver.peer.on_target(lost)
    driver.peer.target_motion.received = time.monotonic() - 2
    before = dict(driver.positions)
    tick(driver)
    assert driver.mode == 'searching' and not driver.fault
    for n in set(before) - {'shoulder_pan'}:
        assert driver.positions[n] == before[n]
    driver.peer.last_frame_time = time.monotonic() - 1
    tick(driver)
    assert driver.mode == 'holding' and driver.peer.target_motion.direction is None
    assert driver.peer.search.started is None


def test_search_reacquires_real_face_and_keeps_fixed_shoulder_target(driver):
    see_edge(driver)
    lost = face(driver)
    lost.valid = False
    driver.peer.on_target(lost)
    driver.peer.target_motion.received = time.monotonic() - 2
    anchor = dict(driver.motion.anchor)
    driver.positions['shoulder_lift'] -= 2
    tick(driver)
    assert driver.mode == 'searching'
    assert driver.motion.goal['shoulder_lift'] == anchor['shoulder_lift']
    # Reacquisition must use newer stamps than the intervening lost-face frame.
    driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'holding'  # First detection immediately pauses the sweep.
    driver.peer.on_target(face(driver))
    driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode in ('tracking', 'centered') and driver.peer.search.started is None
    assert driver.motion.goal['shoulder_lift'] == anchor['shoulder_lift']


def test_provisional_bbox_jump_does_not_erase_last_confirmed_target(driver):
    see_edge(driver)
    old = driver.peer.target_motion.direction.copy()
    jump = face(driver)
    jump.sensor_x = 100.0
    driver.peer.on_target(jump)
    assert driver.peer.stable_targets == 1
    assert np.allclose(driver.peer.target_motion.direction, old)
    lost = face(driver)
    lost.valid = False
    driver.peer.on_target(lost)
    tick(driver)
    assert driver.mode == 'predicting' and not driver.fault


def test_departure_direction_cancels_opposing_old_pan_velocity(driver):
    from soarm_control.utils.target_motion import search_direction
    from soarm_control.utils.wrist_orientation import rotation

    see_edge(driver)
    camera = driver.peer.camera_rotation()
    driver.peer.target_motion.direction = rotation(2, 0.3) @ camera[:, 2]
    shifted = dict(driver.positions)
    shifted['shoulder_pan'] += 0.01 * 4096 / (2 * np.pi)
    desired, _ = search_direction(
        driver.peer.target_motion.direction, np.zeros(3), camera, driver.peer.camera_rotation(shifted)
    )
    driver.motion.velocity[driver.joints.index('shoulder_pan')] = -0.1 * desired
    exchange(driver)
    lost = face(driver)
    lost.valid = False
    driver.peer.on_target(lost)
    assert driver.peer.cancel_velocity
    before = driver.positions['shoulder_pan']
    tick(driver)
    assert (driver.positions['shoulder_pan'] - before) * desired >= 0
    assert driver.peer.loss_event['pan_direction'] == desired


def idle_for_hello(node):
    enable(node)
    node.peer.last_frame_time = node.peer.info_received = time.monotonic()
    tick(node)
    ticket = ReserveArm.Request(reservation_id='hello', acquire=True)
    return ticket


HELLO = dict(allow_arm_hello=True, speed_deg_s=12.0, acceleration_deg_s2=24.0, max_excursion_deg=20.0)


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
def test_arm_hello_arbitration_and_full_stroke(driver):
    from soarm_interfaces.srv import WristMotion

    ticket = idle_for_hello(driver)
    start = dict(driver.positions)
    for mode in ('tracking', 'searching', 'predicting', 'limited'):
        driver.mode = mode
        assert not driver.reserve(ticket, ReserveArm.Response()).success
        assert driver.mode == mode and driver.positions == start
    driver.mode = 'holding'
    assert driver.reserve(ticket, ReserveArm.Response()).success
    motion = WristMotion.Request(reservation_id='wrong', offsets_deg=[30, -30, 0])
    assert driver.wrist_motion(motion, WristMotion.Response()).status == 'rejected'
    motion.reservation_id = ticket.reservation_id
    # Session bounds of +/-20 must reject the entire sweep before starting.
    assert driver.wrist_motion(motion, WristMotion.Response()).status == 'rejected'
    assert driver.positions == start
    driver.motion.excursion = None
    assert driver.wrist_motion(motion, WristMotion.Response()).status == 'running'
    ticket.acquire = False
    assert not driver.reserve(ticket, ReserveArm.Response()).success
    rolls = []
    for _i in range(400):
        driver.peer.on_target(face(driver))
        tick(driver)
        assert not driver.fault
        assert all(driver.positions[n] == start[n] for n in start if n != 'wrist_roll')
        rolls.append(driver.positions['wrist_roll'] - start['wrist_roll'])
        if not driver.gesture.targets:
            break
    assert (max(rolls), min(rolls), rolls[-1]) == (341, -341, 2048 - start['wrist_roll'])
    assert rolls.index(341) < rolls.index(-341)
    assert driver.wrist_motion(motion, WristMotion.Response()).status == 'simulated'
    assert driver.reserve(ticket, ReserveArm.Response()).success
    tick(driver)
    assert driver.mode == 'holding' and driver.peer.target is None
    for _ in range(3):
        driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'tracking'


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
@pytest.mark.parametrize('stop', ['hold', 'lost_controller', 'watchdog'])
def test_arm_hello_stop_never_sweeps_back(driver, stop):
    from soarm_interfaces.srv import WristMotion

    ticket = idle_for_hello(driver)
    driver.motion.excursion = None
    assert driver.reserve(ticket, ReserveArm.Response()).success
    req = WristMotion.Request(reservation_id='hello', offsets_deg=[30, -30, 0])
    assert driver.wrist_motion(req, WristMotion.Response()).status == 'running'
    for _ in range(20):
        tick(driver)
    before = dict(driver.positions)
    assert before['wrist_roll'] > driver.motion.anchor['wrist_roll'] + 25
    if stop == 'hold':
        assert driver.set_enabled(SetBool.Request(data=False), SetBool.Response()).success
        assert driver.motion.goal == before
    elif stop == 'lost_controller':
        driver.renewed -= 2
        tick(driver)
    else:
        driver.last_tick -= 1
        driver.tick()
    assert not driver.enabled and not driver.reservation
    assert bool(driver.fault) == (stop != 'hold')
    assert driver.wrist_motion(req, WristMotion.Response()).status == 'rejected'
    tick(driver)
    assert driver.positions == before


@pytest.mark.parametrize('driver', [dict(HELLO, with_tracker=False)], indirect=True)
def test_gesture_without_tracker_needs_live_console(driver):
    from soarm_interfaces.srv import OperatorSession, WristMotion

    def console(command, owner='test'):
        req = OperatorSession.Request(session_id=owner, command=command, sent_at=time.time())
        return driver.operator_command(req, OperatorSession.Response()).success

    ticket = ReserveArm.Request(reservation_id='hello', acquire=True)
    assert driver.peer is None
    assert not driver.reserve(ticket, ReserveArm.Response()).success
    assert not console('track')
    assert console('gestures')
    assert not console('gestures', 'other')
    driver.motion.excursion = None
    assert not driver.tracking and driver.reserve(ticket, ReserveArm.Response()).success
    req = WristMotion.Request(reservation_id='hello', offsets_deg=[30, -30, 0])
    assert driver.wrist_motion(req, WristMotion.Response()).status == 'running'
    for _ in range(25):
        tick(driver)
    before = dict(driver.positions)
    assert before['wrist_roll'] > driver.motion.anchor['wrist_roll']
    driver.operator_seen -= 1
    tick(driver)
    assert not driver.enabled and driver.motion.goal == before
    assert not console('heartbeat')
    assert not driver.reserve(ticket, ReserveArm.Response()).success


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
def test_small_correction_cannot_be_interrupted_for_wave(driver):
    ticket = idle_for_hello(driver)
    for i in range(3):
        msg = face(driver, 0.02 - i * 0.005)
        msg.sensor_x, msg.sensor_y = 331.0, 240.0
        driver.peer.on_target(msg)
    tick(driver)
    assert driver.mode == 'tracking'
    driver.motion.velocity[0] = 0.12
    assert not driver.reserve(ticket, ReserveArm.Response()).success
    driver.motion.velocity[0] = 0.01
    goal = dict(driver.motion.goal)
    assert not driver.reserve(ticket, ReserveArm.Response()).success
    assert driver.motion.velocity[0] == 0.01 and driver.motion.goal == goal
    msg = face(driver)
    msg.sensor_x, msg.sensor_y = 320.0, 240.0
    driver.peer.on_target(msg)
    tick(driver)
    assert driver.mode == 'centered'
    assert driver.reserve(ticket, ReserveArm.Response()).success
    assert not driver.motion.velocity.any() and driver.motion.goal == driver.positions


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
def test_interrupted_wave_needs_explicit_return(driver):
    from soarm_control.utils.wrist_gesture import ROLL
    from soarm_interfaces.srv import OperatorSession, WristMotion

    def console(command):
        req = OperatorSession.Request(session_id='test', command=command, sent_at=time.time())
        return driver.operator_command(req, OperatorSession.Response()).success

    driver.set_parameters([Parameter('range_mode', value='operating')])
    driver.motion.excursion = None
    assert not console('return')
    ticket = idle_for_hello(driver)
    driver.positions[ROLL] += 5
    start = dict(driver.positions)
    assert driver.reserve(ticket, ReserveArm.Response()).success
    req = WristMotion.Request(reservation_id='hello', offsets_deg=[30, -30, 0])
    assert driver.wrist_motion(req, WristMotion.Response()).status == 'running'
    for _ in range(40):
        tick(driver)
    assert console('hold') and driver.return_origin == 2048
    stopped = dict(driver.positions)
    assert not console('track')
    driver.positions['shoulder_pan'] += 12
    assert not console('return') and not driver.enabled
    driver.positions = dict(stopped)
    assert console('return')
    assert not console('gestures') and not driver.reserve(ticket, ReserveArm.Response()).success
    tick(driver)
    driver.operator_seen -= 1
    tick(driver)
    assert not driver.enabled and driver.return_origin == 2048
    assert console('return')
    for _ in range(100):
        tick(driver)
        assert not driver.tracking and not driver.fault
        if not driver.enabled:
            break
    assert driver.positions == {**start, ROLL: 2048} and not driver.enabled and driver.return_origin is None
    assert not console('return')


@pytest.mark.parametrize('driver', [dict(HELLO, fast_arm_hello=True)], indirect=True)
@pytest.mark.parametrize('stop', ['done', 'hold', 'timeout', 'lost_controller'])
def test_fast_wrist_restores_control_period(driver, stop):
    from soarm_interfaces.srv import WristMotion

    ticket = idle_for_hello(driver)
    driver.motion.excursion = None
    assert driver.reserve(ticket, ReserveArm.Response()).success
    req = WristMotion.Request(reservation_id='hello', offsets_deg=[30, -30, 0])
    assert driver.wrist_motion(req, WristMotion.Response()).status == 'running'
    assert driver.fast_profile and driver.control_timer.timer_period_ns == 20_000_000
    start = driver.gesture.started
    for i in range(1, 150):
        now = start + i * 0.02
        driver.renewed = now
        driver.gesture_step(now, 0.02)
        if not driver.gesture.targets or (i == 25 and stop != 'done'):
            break
    if stop == 'done':
        assert not driver.gesture.targets and driver.return_origin is None
    elif stop == 'hold':
        assert driver.set_enabled(SetBool.Request(data=False), SetBool.Response()).success
    else:
        driver.renewed = time.monotonic() - (2 if stop == 'lost_controller' else 0)
        if stop == 'timeout':
            driver.gesture.started -= 3
        tick(driver)
        assert driver.fault and not driver.enabled and driver.return_origin
    assert not driver.fast_profile and driver.control_timer.timer_period_ns == 50_000_000


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
@pytest.mark.parametrize('scenario', ['resume', 'hold', 'lost_console', 'drift', 'torque_off', 'hot_again'])
def test_thermal_pause(driver, scenario):
    from soarm_interfaces.srv import OperatorSession

    def console(command):
        req = OperatorSession.Request(session_id='test', command=command, sent_at=time.time())
        return driver.operator_command(req, OperatorSession.Response()).success

    assert console('track')
    bus = driver.bus = MagicMock(armed=True, write_counts={}, last_written_goal=dict(driver.positions))
    bus.read.return_value = dict(driver.positions)
    bus.read_positions.return_value = dict(driver.positions)
    bus.health = {n: dict(temperature=33, torque=1, moving=0) for n in driver.positions}
    hot = bus.health['shoulder_pan']
    hot['temperature'] = 67
    tick(driver)
    bus.hold.assert_called_once()
    assert driver.mode == 'cooling' and driver.tracking and not driver.fault
    assert console('heartbeat') and not console('gestures')
    assert not driver.reserve(
        ReserveArm.Request(acquire=True, reservation_id='test'), ReserveArm.Response()
    ).success
    hot['temperature'] = 49
    tick(driver)
    driver.cooled_since -= 31
    tick(driver)
    assert driver.mode == 'resuming'
    if scenario == 'hold':
        assert console('hold')
    elif scenario == 'lost_console':
        driver.operator_seen -= 1
    elif scenario == 'drift':
        bus.read.return_value['shoulder_pan'] += 35
    elif scenario == 'torque_off':
        hot['torque'] = 0
    elif scenario == 'hot_again':
        hot['temperature'] = 51
    driver.cooled_since -= 4
    for _ in range(3):
        driver.peer.on_target(face(driver))
    tick(driver)
    tick(driver)
    bus.command.assert_not_called()
    if scenario == 'resume':
        assert driver.mode == 'holding' and driver.tracking and driver.peer.target is None
        for _ in range(3):
            driver.peer.on_target(face(driver))
        tick(driver)
        bus.command.assert_called_once()
    elif scenario == 'hot_again':
        assert driver.mode == 'cooling' and driver.cooled_since is None
    elif scenario in ('drift', 'torque_off'):
        assert driver.fault and not driver.enabled
    else:
        assert not driver.enabled and not driver.tracking and not driver.fault
    driver.bus = None


@pytest.mark.parametrize(
    'bad',
    [
        'generation',
        'sample',
        'joints',
        'nan',
        'speed',
        'short',
        'no_face',
        'moving_hold',
        'no_reply',
        'two_publishers',
    ],
)
def test_reject_unsafe_or_missing_plan_and_hold(driver, bad):
    enable(driver)
    for _ in range(3):
        driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'tracking'
    before = dict(driver.positions)
    driver.peer.on_state(driver.tracking_state())
    cmd = driver.peer.commands.publish.call_args.args[0]
    if bad == 'generation':
        cmd.generation -= 1
    elif bad == 'sample':
        cmd.sample -= 1
    elif bad == 'joints':
        cmd.joints[0] = 'gripper'
    elif bad == 'nan':
        cmd.velocity[0] = float('nan')
    elif bad == 'speed':
        cmd.velocity[0] = driver.motion.speed * 2
    elif bad == 'short':
        cmd.velocity = [0.0]
    elif bad == 'moving_hold':
        cmd.mode = 'holding'
    elif bad == 'no_face':
        cmd.stable_targets = 0
    elif bad == 'two_publishers':
        driver.on_command(cmd)
        from copy import deepcopy

        cmd = deepcopy(cmd)
        cmd.tracker_id ^= 1
    if bad != 'no_reply':
        driver.on_command(cmd)
    driver.tick()
    assert driver.mode == 'holding' and not driver.fault
    assert not driver.motion.velocity.any() and driver.positions == before
    driver.on_command(cmd)
    assert driver.reply is None
    tick(driver)
    assert not driver.plan or driver.plan.stable_targets == 0


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
def test_reservation_excludes_other_requesters_and_late_tracking(driver):
    ticket = idle_for_hello(driver)
    exchange(driver)
    old = driver.reply
    assert driver.reserve(ticket, ReserveArm.Response()).success
    other = ReserveArm.Request(reservation_id='another', acquire=True)
    assert not driver.reserve(other, ReserveArm.Response()).success
    other.acquire = False
    assert not driver.reserve(other, ReserveArm.Response()).success
    driver.on_command(old)
    assert driver.reply is None and driver.reservation == 'hello'
    ticket.acquire = False
    assert driver.reserve(ticket, ReserveArm.Response()).success
    driver.on_command(old)
    assert driver.reply is None and not driver.can_yield()


def test_expired_reply_cannot_drive_even_with_matching_sample(driver, monkeypatch):
    enable(driver)
    for _ in range(3):
        driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'tracking'
    exchange(driver)
    before = dict(driver.positions)
    expired = driver.reply.sample + 150_000_001
    monkeypatch.setattr(time, 'monotonic_ns', lambda: expired)
    driver.tick()
    assert driver.mode == 'holding' and driver.positions == before
    assert not driver.tracker_ready()


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
def test_moving_encoder_vetoes_greeting_without_requesting_a_stop(driver):
    ticket = idle_for_hello(driver)
    bus = driver.bus = MagicMock(health={'shoulder_pan': {'moving': 1}})
    assert not driver.reserve(ticket, ReserveArm.Response()).success
    bus.confirmed_stop.assert_not_called()
    bus.command.assert_not_called()
    driver.bus = None


def test_sensor_fault_at_image_edge_stops_instead_of_searching(driver):
    see_edge(driver)
    tick(driver)
    before = dict(driver.positions)
    lost = face(driver)
    lost.valid = False
    lost.sensor_fault = True
    driver.peer.on_target(lost)
    tick(driver)
    assert driver.mode == 'holding' and driver.positions == before
    assert driver.peer.target_motion.direction is None
    assert not driver.plan.can_yield
    for _ in range(2):
        driver.peer.on_target(face(driver))
    tick(driver)
    assert driver.mode == 'holding'


def test_old_camera_frame_cannot_extend_motion_by_another_full_timeout(driver):
    enable(driver)
    for lag in (0.38, 0.37, 0.36):
        driver.peer.on_target(face(driver, lag))
    assert driver.peer.last_frame_time <= time.monotonic() - 0.35
    info = driver.peer.info
    info.d = [1.0, 1.0]
    driver.peer.on_info(info)
    tick(driver)
    assert driver.mode == 'holding' and driver.peer.target is None


def test_replay_cannot_enable_after_console_stop(driver):
    from soarm_interfaces.srv import OperatorSession

    request = OperatorSession.Request(session_id='operator', command='gestures', sent_at=time.time())
    assert driver.operator_command(request, OperatorSession.Response()).success
    hold = OperatorSession.Request(session_id='operator', command='hold', sent_at=time.time())
    assert driver.operator_command(hold, OperatorSession.Response()).success
    assert not driver.operator_command(request, OperatorSession.Response()).success
    assert not driver.enabled


@pytest.mark.parametrize('driver', [HELLO], indirect=True)
def test_reservation_id_is_private_and_loss_of_torque_stops_tracking(driver):
    ticket = idle_for_hello(driver)
    assert driver.reserve(ticket, ReserveArm.Response()).success
    with patch.object(driver, 'write_status') as status:
        driver.publish_state(time.monotonic())
    data = status.call_args.args[0]
    assert data['reserved'] and 'reservation' not in data
    ticket.acquire = False
    assert driver.reserve(ticket, ReserveArm.Response()).success
    bus = driver.bus = MagicMock(armed=True, write_counts={}, last_written_goal=dict(driver.positions))
    bus.read.return_value = dict(driver.positions)
    bus.health = {n: dict(temperature=33, torque=1, moving=0) for n in driver.positions}
    bus.health['elbow_flex']['torque'] = 0
    tick(driver)
    assert not driver.enabled and driver.mode == 'fault' and 'torque' in driver.fault
    bus.hold.assert_called_once()
    driver.bus = None


def test_duplex_has_no_motion_test_service(context):
    from soarm_control.nodes.duplex_node import DuplexNode

    node = DuplexNode()
    try:
        assert '/duplex/test_wave' not in dict(node.get_service_names_and_types())
    finally:
        node.destroy_node()


def test_status_snapshot_preserves_previous_data_on_serialization_error(tmp_path):
    from soarm_control.utils.telemetry import write_telemetry

    path = tmp_path / 'state.json'
    write_telemetry(path, {'mode': 'holding'})
    with pytest.raises(ValueError):
        write_telemetry(path, {'invalid': float('nan')})
    assert json.loads(path.read_text()) == {'mode': 'holding'}
    assert list(tmp_path.iterdir()) == [path]
