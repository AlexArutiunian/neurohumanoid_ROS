"""Visual servo planner. No motor access or driver process dependency."""

import json
import math
import secrets
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String

from soarm_interfaces.msg import FaceTarget, TrackingCommand, TrackingState

from ..utils.common import TRACKING_QOS
from ..utils.target_motion import DirectionTarget, PanSearch, away_turn, search_direction, sound_turn
from ..utils.visual_servo import angular_velocity, camera_basis
from ..utils.wrist_orientation import JOINTS, wrist_rotation

ACTIVE_MODES = ('holding', 'centered', 'tracking', 'limited', 'predicting', 'searching', 'sound_search', 'averted')


class LocoTrackerNode(Node):
    def __init__(self):
        super().__init__('loco_tracker')
        self.tracker_id = secrets.randbits(64) or 1
        self.state = None
        self.target = None
        self.previous_target = None
        self.last_target_stamp = 0
        self.stable_targets = 0
        self.info = None
        self.info_received = 0
        self.error_px = None
        self.target_motion = DirectionTarget()
        self.face_visible = False
        self.last_frame_time = 0
        self.search = PanSearch()
        self.call_active = False
        self.averted = False
        self.sound_elbow = self.declare_parameter('sound_elbow_ticks', -1).value
        self.last_call = -math.inf
        self.sound_yaw = self.declare_parameter('sound_yaw_deg', 180.0).value
        if self.declare_parameter('sound_call', False).value:
            self.create_subscription(String, '/audio/call', self.on_call, 1)
        self.loss_pan_anchor = None
        self.confirmed_x = 0.5
        self.loss_pan_direction = 1.0
        self.loss_event = {}
        self.candidate_changed = False
        self.cancel_velocity = False
        self.create_subscription(FaceTarget, '/cv/face_target', self.on_target, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/wrist/camera_info', self.on_info, qos_profile_sensor_data)
        self.commands = self.create_publisher(TrackingCommand, '/loco/command', TRACKING_QOS)
        self.create_subscription(TrackingState, '/motor/tracking_state', self.on_state, TRACKING_QOS)

    def on_state(self, state):
        if self.state is not None and state.sample <= self.state.sample:
            return
        if (
            set(state.joints) not in ({'shoulder_pan', 'wrist_flex'}, {'shoulder_pan', 'elbow_flex', 'wrist_flex'})
            or len(set(state.joints)) != len(state.joints)
            or any(len(a) != len(state.joints) for a in (state.lower, state.upper, state.blocked, state.goal))
        ):
            self.clear_target()
            return
        if self.state is None or self.state.generation != state.generation:
            self.clear_target()
            if state.mode == 'averted':
                self.averted = True
        if state.mode in ('disabled', 'resume_tracking'):
            self.averted = False
        self.state = state
        self.positions = dict(zip(JOINTS, state.positions, strict=True))
        self.origins = dict(zip(JOINTS, np.reshape(state.origin_rpy, (5, 3)), strict=True))
        self.mount = dict(
            encoder_zero=dict(zip(JOINTS, state.encoder_zero, strict=True)),
            optical_axis_in_gripper=state.optical_axis,
            sensor_up_in_gripper=state.sensor_up,
        )
        self.bounds = dict(zip(state.joints, zip(state.lower, state.upper, strict=True), strict=True))
        self.blocked_directions = {j: v for j, v in zip(state.joints, state.blocked, strict=True) if v}
        self.commands.publish(self.plan(time.monotonic()))

    def on_info(self, msg):
        if (
            msg.header.frame_id != 'wrist_camera_sensor_optical_frame'
            or not msg.width
            or not msg.height
            or len(msg.d) not in (0, 4, 5, 8, 12, 14)
            or not np.isfinite(msg.k).all()
            or msg.k[0] <= 0
            or msg.k[4] <= 0
            or not np.isfinite(msg.d).all()
        ):
            self.info = None
            self.clear_target()
            return
        self.info, self.info_received = msg, time.monotonic()

    def on_target(self, msg):
        if self.state is None:
            return
        now_ros = self.get_clock().now().nanoseconds / 1e9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if (
            msg.sensor_fault
            or msg.header.frame_id != 'wrist_camera_sensor_optical_frame'
            or not np.isfinite([msg.sensor_x, msg.sensor_y, msg.confidence]).all()
            or not msg.image_width
            or not msg.image_height
            or not -0.03 <= now_ros - stamp < self.state.target_timeout
        ):
            self.last_frame_time = 0.0
            self.clear_target('invalid_frame')
            return
        if stamp <= self.last_target_stamp:
            return  # replayed frames never refresh the target watchdog
        self.last_target_stamp = stamp
        self.last_frame_time = time.monotonic() - max(0.0, now_ros - stamp)
        # Still require fresh, valid camera frames throughout the turn.
        if self.averted:
            return
        valid = (
            msg.valid
            and msg.confidence >= self.state.min_confidence
            and 0 <= msg.sensor_x < msg.image_width
            and 0 <= msg.sensor_y < msg.image_height
        )
        point = np.array([msg.sensor_x / msg.image_width, msg.sensor_y / msg.image_height])
        jump = self.previous_target is not None and np.linalg.norm(point - self.previous_target) > 0.18
        if not valid:
            if self.face_visible and self.target_motion.direction is not None and self.loss_pan_anchor is None:
                # A missing face in the middle is an occlusion, not a pan request.
                if 0.2 <= self.confirmed_x <= 0.8:
                    self.loss_event = dict(reason='occluded', x=self.confirmed_x, stamp=time.time())
                    self.clear_target()
                    return
                self.loss_pan_anchor = self.positions['shoulder_pan']
                shifted = dict(self.positions)
                shifted['shoulder_pan'] += 0.01 * 4096 / (2 * math.pi)
                self.loss_pan_direction, event = search_direction(
                    self.target_motion.direction,
                    self.target_motion.velocity,
                    self.camera_rotation(),
                    self.camera_rotation(shifted),
                )
                self.loss_event = dict(
                    event,
                    stamp=time.time(),
                    pan_direction=self.loss_pan_direction,
                    pan_at_loss=self.loss_pan_anchor,
                    x=self.confirmed_x,
                )
                if not self.loss_pan_direction:
                    self.clear_target()
                    return
                if event.get('discard_prediction'):
                    self.target_motion.velocity[:] = 0
                self.cancel_velocity = self.state.pan_velocity * self.loss_pan_direction < 0
                self.search.clear()
            self.target, self.stable_targets, self.previous_target = None, 0, None
            self.face_visible = False
            return
        if self.call_active:
            self.search.clear()
            self.call_active = False
            self.cancel_velocity = True
        self.face_visible = True
        if jump:
            self.candidate_changed = True
        self.stable_targets = 1 if jump or self.target is None else self.stable_targets + 1
        self.previous_target = point
        self.target = (msg, self.last_frame_time, stamp)
        if self.stable_targets >= 3 and self.info is not None:
            self.search.clear()
            self.loss_pan_anchor = None
            if (msg.image_width, msg.image_height) != (self.info.width, self.info.height):
                self.clear_target()
                return
            point = np.array([[[msg.sensor_x, msg.sensor_y]]], dtype=np.float64)
            ray = cv2.undistortPoints(
                point, np.asarray(self.info.k).reshape(3, 3), np.asarray(self.info.d)
            ).reshape(2)
            if self.candidate_changed:
                self.target_motion.clear()
                self.candidate_changed = False
            self.confirmed_x = float(point[0, 0, 0]) / msg.image_width
            self.target_motion.observe(self.camera_rotation() @ np.array([*ray, 1.0]), self.last_frame_time, stamp)

    def camera_rotation(self, positions=None):
        return wrist_rotation(
            self.positions if positions is None else positions, self.origins, self.mount['encoder_zero']
        ) @ camera_basis(self.mount)

    def on_call(self, msg):
        """Accept only a fresh local command during an operator-enabled tracking session."""
        now = time.monotonic()
        state = self.state
        if not state or state.mode not in ACTIVE_MODES:
            return
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict) or event.get('command', 'here') not in ('here', 'away'):
                return
            away = event.get('command') == 'away'
            stamp, started, angle = (float(event[k]) for k in ('stamp', 'started', 'angle_deg'))
        except (ValueError, KeyError, TypeError, OverflowError):
            return
        if not (
            0 <= now - stamp < 0.35
            and stamp - self.last_call >= 4
            and state.generation / 1e9 <= started < stamp
            and stamp - started <= 4.5
            and -90 <= angle <= 90
            and 0 <= now - state.sample / 1e9 < 0.15
        ):
            return
        if away and self.averted:
            self.get_logger().info('Voice away ignored: already turning or averted')
            return
        if (
            self.info is None
            or now - min(self.info_received, self.last_frame_time) >= state.target_timeout
            or not state.search_span_deg
            or not state.search_timeout
            or (not away and not self.averted and (self.face_visible or self.call_active))
        ):
            return
        self.last_call = stamp
        pan = 'shoulder_pan'
        start = self.positions[pan]
        if away:
            turn = away_turn(start, self.bounds[pan])
        else:
            shifted = dict(self.positions)
            shifted[pan] += 0.01 * 4096 / (2 * math.pi)
            turn = sound_turn(
                self.camera_rotation()[:, 2], self.camera_rotation(shifted)[:, 2], self.sound_yaw, angle
            )
            if turn is not None:
                turn = float(np.clip(turn, -state.search_span_deg, state.search_span_deg))
        if turn is None or turn * self.blocked_directions.get(pan, 0) > 0:
            if away or self.averted:
                self.clear_target()
                self.averted = away
            self.get_logger().warning('Voice turn skipped: blocked or ambiguous direction')
            return
        self.clear_target('voice_override')
        self.averted = away
        self.cancel_velocity = True
        self.loss_event = dict(
            reason='turn_away' if away else 'voice_call',
            angle_deg=angle,
            turn_deg=turn,
            pan_start=start,
            stamp=time.time(),
        )
        if not turn and (away or not self.elbow_delta()):
            return
        self.call_active = True
        self.search.start(
            now,
            start,
            np.sign(turn),
            self.bounds[pan],
            (abs(turn) or state.search_span_deg) * 4096 / 360,
            state.search_timeout,
        )
        self.get_logger().info(
            f'Voice {"away" if away else "here"} mic={angle:+.0f}° pan={start:.0f} turn={turn:+.1f}°'
        )

    def elbow_delta(self):
        joint = 'elbow_flex'
        lo, hi = self.bounds.get(joint, (1, 0))
        if not lo <= self.sound_elbow <= hi:
            return 0
        delta = self.sound_elbow - self.positions[joint]
        if abs(delta) <= 8 or delta * self.blocked_directions.get(joint, 0) > 0:
            return 0
        return delta

    def clear_target(self, reason='interrupted'):
        if self.call_active and self.averted:
            moved = (self.positions['shoulder_pan'] - self.loss_event['pan_start']) * 360 / 4096
            self.loss_event.update(stop=reason, moved_deg=round(moved, 2))
            self.get_logger().info(f'Voice away stop={reason} moved={moved:+.1f}°')
        self.call_active = False
        self.target, self.previous_target, self.stable_targets = None, None, 0
        self.error_px = None
        self.target_motion.clear()
        self.face_visible = False
        self.search.clear()
        self.loss_pan_anchor = None
        self.candidate_changed = False
        self.cancel_velocity = False

    def can_yield(self, now, mode):
        if mode not in ('centered', 'holding') or self.cancel_velocity:
            return False
        if self.info is None or now - min(self.info_received, self.last_frame_time) >= self.state.target_timeout:
            return False
        if mode == 'holding':
            return not self.face_visible and self.target_motion.direction is None
        if not self.target or self.stable_targets < 3 or not self.face_visible:
            return False
        tolerance = self.state.resume_tolerance_px
        if (
            now - self.target[1] >= self.state.target_timeout
            or self.error_px is None
            or max(map(abs, self.error_px)) > tolerance
        ):
            return False
        face = self.target[0]
        return (
            max(abs(face.sensor_x - (face.image_width - 1) / 2), abs(face.sensor_y - (face.image_height - 1) / 2))
            <= tolerance
        )

    def plan(self, now):
        state = self.state
        cmd = TrackingCommand(
            generation=state.generation,
            sample=state.sample,
            tracker_id=self.tracker_id,
            joints=list(state.joints),
            mode='holding',
            velocity=[0.0] * len(state.joints),
        )
        if state.mode in ACTIVE_MODES:
            cmd.reset_velocity = self.cancel_velocity
            self.cancel_velocity = False
            self.advance(cmd, now)
            cmd.can_yield = not cmd.reset_velocity and self.can_yield(now, cmd.mode)
        elif self.call_active:
            self.clear_target()
        cmd.stable_targets = self.stable_targets
        cmd.error_px = self.error_px or []
        cmd.search_phase = self.search.phase if self.search.started is not None else -1
        cmd.loss_json = json.dumps(self.loss_event)
        return cmd

    def advance(self, cmd, now):
        target_ok = self.target is not None and now - self.target[1] < self.state.target_timeout
        target_ok = target_ok and self.stable_targets >= 3
        predicting = not self.face_visible and self.target_motion.direction is not None
        stream_ok = (
            self.info is not None
            and now - self.info_received < self.state.target_timeout
            and now - self.last_frame_time < self.state.target_timeout
        )
        if not stream_ok:
            self.clear_target('camera_timeout')
        if self.call_active:
            if self.search_step(cmd, now):
                return
            reason = 'timeout' if now - self.search.started > self.search.timeout else 'turn_complete'
            if (
                self.averted
                and abs(self.search.targets[0] - self.positions['shoulder_pan']) > 8
                and reason != 'timeout'
            ):
                reason = 'blocked'
            self.clear_target(reason)
        if self.averted:
            cmd.mode = 'averted'
            return
        ray = (
            self.target_motion.camera_ray(
                self.camera_rotation(),
                now,
                self.state.prediction_timeout if predicting else self.state.target_timeout,
                extrapolate=predicting,
            )
            if stream_ok and (target_ok or predicting)
            else None
        )
        target_ok = ray is not None
        if not target_ok and stream_ok and predicting:
            if self.search_step(cmd, now):
                return
        if not target_ok:
            self.error_px = None
            if self.target and now - self.target[1] >= self.state.target_timeout:
                self.clear_target()
        else:
            k = np.asarray(self.info.k).reshape(3, 3)
            pixel = cv2.projectPoints(
                np.array([[*ray, 1.0]]), np.zeros(3), np.zeros(3), k, np.asarray(self.info.d)
            )[0].reshape(2)
            center = np.array([(self.info.width - 1) / 2, (self.info.height - 1) / 2])
            error_px = pixel - center
            self.error_px = error_px.tolist()
            tolerance = (
                self.state.resume_tolerance_px if self.state.mode == 'centered' else self.state.center_tolerance_px
            )
            if max(abs(error_px)) <= tolerance:
                cmd.mode = 'predicting' if predicting else 'centered'
            else:
                desired_ray = cv2.undistortPoints(center.reshape(1, 1, 2), k, np.asarray(self.info.d)).reshape(2)
                excluded = dict(self.blocked_directions)
                if predicting and self.loss_event:
                    opposite = -self.loss_pan_direction
                    excluded['shoulder_pan'] = (
                        2 if excluded.get('shoulder_pan', opposite) != opposite else opposite
                    )
                velocity, blocked = angular_velocity(
                    self.positions,
                    self.origins,
                    self.mount,
                    ray,
                    self.state.joints,
                    gain=self.state.gain,
                    bounds=self.bounds,
                    desired_ray=desired_ray,
                    max_speed=self.state.speed,
                    return_blocked=True,
                    commanded=dict(zip(self.state.joints, self.state.goal, strict=True)),
                    blocked_directions=excluded,
                )
                cmd.velocity = velocity.tolist()
                cmd.limited = blocked
                cmd.mode = (
                    'limited'
                    if blocked and np.max(np.abs(velocity)) < 1e-4
                    else 'predicting'
                    if predicting
                    else 'tracking'
                )

    def search_step(self, cmd, now):
        if not self.state.search_span_deg or not self.state.search_timeout:
            return None
        pan = 'shoulder_pan'
        if self.search.started is None:
            anchor = self.positions[pan] if self.loss_pan_anchor is None else self.loss_pan_anchor
            self.search.start(
                now,
                anchor,
                self.loss_pan_direction,
                self.bounds[pan],
                self.state.search_span_deg * 4096 / 360,
                self.state.search_timeout,
            )
            cmd.reset_velocity = True
        if now - self.search.started > self.search.timeout:
            return None
        target = self.search.target(now, self.positions[pan], self.blocked_directions.get(pan, 0))
        elbow = self.elbow_delta() if self.call_active and not self.averted else 0
        if target is None and not elbow:
            return None
        delta = np.zeros(len(self.state.joints))
        if target is not None:
            delta[self.state.joints.index(pan)] = target - self.positions[pan]
        if elbow:
            delta[self.state.joints.index('elbow_flex')] = elbow
        cmd.pan_lower, cmd.pan_upper = float(self.search.lower), float(self.search.upper)
        cmd.velocity = np.clip(2 * delta * 2 * math.pi / 4096, -self.state.speed, self.state.speed).tolist()
        self.error_px, cmd.mode = None, 'sound_search' if elbow else 'searching'
        return True


def main(args=None):
    rclpy.init(args=args)
    node = LocoTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
