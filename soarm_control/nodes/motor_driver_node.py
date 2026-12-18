"""Exclusive servo owner. All callbacks share one single-threaded executor."""

import json
import math
import time
import xml.etree.ElementTree as ET
from contextlib import suppress
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from soarm_interfaces.msg import TrackingCommand, TrackingState
from soarm_interfaces.srv import OperatorSession, PalmMotion, ReserveArm, WristMotion

from ..utils.common import TRACKING_QOS
from ..utils.palm_ik import ARM, TICKS, PalmIK
from ..utils.palm_reach import PalmReach
from ..utils.servo_bus import ServoBus, tracking_limit
from ..utils.telemetry import write_telemetry
from ..utils.visual_servo import BoundedMotion
from ..utils.wrist_gesture import ROLL, WristGesture
from ..utils.wrist_orientation import JOINTS, BinaryFlip, vertical_score, wrist_rotation

COOLING = ('cooling', 'resuming')


class MotorDriverNode(Node):
    def __init__(self):
        # Limits and file paths are validated at startup and must not change over DDS.
        super().__init__('motor_driver', start_parameter_services=False)
        defaults = dict(
            dry_run=True,
            port='',
            calibration_file='',
            mount_file='',
            urdf_file='',
            orientation_output='',
            speed_deg_s=3.0,
            acceleration_deg_s2=6.0,
            max_excursion_deg=8.0,
            margin_ticks=20,
            target_timeout=0.45,
            min_confidence=0.85,
            gain=0.5,
            min_voltage=10.5,
            max_voltage=13.0,
            max_temperature=60,
            max_load=400,
            tracking_joints=['shoulder_pan', 'wrist_flex'],
        )
        defaults.update(range_mode='session', operating_limits_file='', adopt_existing_hold=False)
        defaults.update(center_tolerance_px=6.0, resume_tolerance_px=10.0)
        defaults.update(stall_timeout=3.0, temperature_warning=50)
        defaults.update(status_output='', allow_arm_hello=False, fast_arm_hello=False, with_tracker=True)
        defaults.update(motor_speed_deg_s=12.0, motor_acceleration=254, wrist_speed_deg_s=0.0)
        defaults.update(max_following_error_deg=4.0, prediction_timeout=1.2)
        defaults.update(sound_elbow_ticks=-1, fast_tracking=False)
        defaults.update(search_span_deg=30.0, search_timeout=16.0)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.sound_elbow = self.p('sound_elbow_ticks')
        self.dry_run = self.p('dry_run')
        self.bus = None
        self.enabled = False
        self.mode = 'unconfigured'
        self.fault = ''
        self.reservation = ''
        self.gesture = None
        self.return_origin = self.return_pose = None
        self.renewed = 0.0
        self.operator = ''
        self.operator_seen = 0.0
        self.last_operator_stamp = 0.0
        self.with_tracker = self.p('with_tracker')
        self.blocked_directions = {}
        self.clear_target()
        if self.with_tracker:
            self.feedback = self.create_publisher(TrackingState, '/motor/tracking_state', TRACKING_QOS)
            self.create_subscription(TrackingCommand, '/loco/command', self.on_command, qos_profile_sensor_data)
            self.create_service(SetBool, '/loco/set_enabled', self.set_tracking)
        self.tracking = False
        self.last_tick = time.monotonic()
        self.last_cycle = (0.0, 0.0, 0.0)
        self.last_publish = 0
        self.command_velocity = {}
        self.orientation = BinaryFlip()
        self.status = self.create_publisher(String, '/loco/status', 10)
        self.joint_states = self.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
        self.create_service(OperatorSession, '/motor/operator', self.operator_command)
        self.create_service(ReserveArm, '/motor/reserve_arm', self.reserve)
        self.create_service(WristMotion, '/motor/wrist_motion', self.wrist_motion)
        self.hand_reach = self.declare_parameter('hand_reach', False).value
        if self.hand_reach:
            self.create_service(PalmMotion, '/motor/palm_motion', self.palm_motion)
        self.cooled_since = None
        self.configured = False
        self.control_timer = self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.fast_profile = False
        if not self.p('calibration_file') or not self.p('mount_file'):
            self.get_logger().warning('Motor driver inactive: set calibration_file and mount_file')
            return
        self.calibration = json.loads(Path(self.p('calibration_file')).expanduser().read_text())
        names = JOINTS + ['gripper']
        if set(self.calibration) != set(names):
            raise ValueError('Expected calibration for exactly five SO101 joints and gripper')
        for mid, name in enumerate(names, 1):
            c = self.calibration[name]
            if c['id'] != mid or not 0 <= c['range_min'] < c['range_max'] <= 4095:
                raise ValueError(f'Invalid calibration for {name}')
        self.mount = json.loads(Path(self.p('mount_file')).expanduser().read_text())
        if self.mount.get('encoder_resolution', 4096) != 4096:
            raise ValueError('This STS3215 controller requires encoder_resolution=4096')
        self.orientation = BinaryFlip(initial=self.mount.get('initial_flip', False))
        self.basis_axis = self.mount['optical_axis_in_gripper']
        self.basis_up = self.mount['sensor_up_in_gripper']
        vertical_score(np.eye(3), self.basis_axis, self.basis_up)
        urdf = self.p('urdf_file') or str(
            Path(get_package_share_directory('soarm_control')) / 'config/so101_new_calib.urdf'
        )
        root = ET.parse(urdf)
        if self.hand_reach:
            self.link_offsets = {
                n: np.fromstring(root.find(f"joint[@name='{n}']/origin").get('xyz'), sep=' ')
                for n in [*JOINTS, 'gripper_frame_joint']
            }
        self.origins = {
            n: list(map(float, root.find(f"joint[@name='{n}']/origin").get('rpy').split())) for n in JOINTS
        }
        margin = self.p('margin_ticks')
        if margin < 5:
            raise ValueError('margin_ticks must be at least 5')
        self.bounds = {n: (c['range_min'] + margin, c['range_max'] - margin) for n, c in self.calibration.items()}
        if any(lo >= hi for lo, hi in self.bounds.values()):
            raise ValueError('Calibration ranges too narrow for requested margin')
        self.joints = self.p('tracking_joints')
        if len(set(self.joints)) != len(self.joints) or set(self.joints) not in (
            {'shoulder_pan', 'wrist_flex'},
            {'shoulder_pan', 'elbow_flex', 'wrist_flex'},
        ):
            raise ValueError('Use shoulder_pan/wrist_flex, optionally with elbow_flex')
        range_mode = self.p('range_mode')
        if range_mode not in ('session', 'operating'):
            raise ValueError('range_mode must be session or operating')
        if range_mode == 'operating':
            if not self.p('operating_limits_file'):
                raise ValueError('Operating mode requires explicit operating_limits_file')
            limits = json.loads(Path(self.p('operating_limits_file')).expanduser().read_text())
            if set(limits) != set(self.joints):
                raise ValueError('Operating limits must specify every tracking joint')
            for name in self.joints:
                lower, upper = limits[name]
                old_lower, old_upper = self.bounds[name]
                if not old_lower <= lower < upper <= old_upper:
                    raise ValueError(f'{name}: operating range outside calibration safety bounds')
                self.bounds[name] = (lower, upper)
        speed, acceleration = math.radians(self.p('speed_deg_s')), math.radians(self.p('acceleration_deg_s2'))
        excursion = self.p('max_excursion_deg')
        if (
            not 0 < self.p('speed_deg_s') <= 15
            or not 0 < self.p('acceleration_deg_s2') <= 30
            or not 0 < excursion <= 20
        ):
            raise ValueError('Limits: speed <=15 deg/s, acceleration <=30 deg/s2, excursion <=20 degrees')
        if (
            not self.p('speed_deg_s') <= self.p('motor_speed_deg_s') <= 20
            or not 1 <= self.p('motor_acceleration') <= 254
        ):
            raise ValueError('Invalid native motor speed/acceleration profile')
        self.wrist_speed = math.radians(self.p('wrist_speed_deg_s') or self.p('speed_deg_s'))
        if not 0 < self.wrist_speed <= math.radians(self.p('motor_speed_deg_s')):
            raise ValueError('Wrist speed must stay within the native motor profile')
        if not 1 <= self.p('max_following_error_deg') <= 5 or not 0 <= self.p('prediction_timeout') <= 1.5:
            raise ValueError('Following error must be 1..5 degrees; prediction 0..1.5 seconds')
        if not 0 <= self.p('search_span_deg') <= 60 or not 0 <= self.p('search_timeout') <= 30:
            raise ValueError('Search span must be 0..60 degrees; timeout 0..30 seconds')
        if not 0.1 <= self.p('target_timeout') <= 0.6 or not 0.8 <= self.p('min_confidence') <= 1:
            raise ValueError('Invalid target timeout/confidence')
        if not 0 < self.p('gain') <= 1:
            raise ValueError('Invalid gain')
        if not 1 <= self.p('center_tolerance_px') <= self.p('resume_tolerance_px') <= 30:
            raise ValueError('Center tolerances must satisfy 1 <= center <= resume <= 30 pixels')
        if not 1 <= self.p('stall_timeout') <= 10 or not 0 < self.p('temperature_warning') < self.p(
            'max_temperature'
        ):
            raise ValueError('Invalid progress watchdog or temperature warning')
        self.base_speed = speed
        fast = self.p('fast_tracking') and self.with_tracker
        peak = tracking_limit(speed) if fast else speed
        self.motion = BoundedMotion(
            self.joints,
            self.bounds,
            peak,
            acceleration,
            excursion * 4096 / 360 if range_mode == 'session' else None,
            max_following_error_ticks=self.p('max_following_error_deg') * 4096 / 360,
        )
        self.palm_profile = None
        profile = self.declare_parameter('palm_ik_file', '').value
        if self.hand_reach and profile:
            if range_mode != 'operating' or set(self.joints) != set(ARM) - {'shoulder_lift'}:
                raise ValueError('Palm IK requires operating mode and the three-axis tracker')
            self.palm_profile = json.loads(Path(profile).expanduser().read_text())
            if (
                type(self.palm_profile['samples']) is not int
                or self.palm_profile['samples'] < 8
                or not 0 <= self.palm_profile['max_residual_m'] <= 0.008
                or not 0 <= self.palm_profile['rotation_spread_deg'] <= 3
            ):
                raise ValueError('Palm calibration failed quality checks')
            self.urdf_bounds = {}
            zero = self.mount.get('encoder_zero', 2048)
            for name in ARM:
                origin = zero[name] if isinstance(zero, dict) else zero
                limit = root.find(f"joint[@name='{name}']/limit")
                self.urdf_bounds[name] = (
                    math.ceil(origin + float(limit.get('lower')) * TICKS),
                    math.floor(origin + float(limit.get('upper')) * TICKS),
                )
            PalmIK(self, self.palm_profile)  # Reject bad geometry before opening the bus.
        # Never construct a serial bus in dry-run mode.
        self.positions = {n: (c['range_min'] + c['range_max']) / 2 for n, c in self.calibration.items()}
        if not self.dry_run:
            if not self.p('port'):
                raise ValueError('Hardware mode requires an explicit serial port')
            self.bus = ServoBus(
                self.p('port'),
                self.calibration,
                speed,
                self.p('min_voltage'),
                self.p('max_voltage'),
                self.p('max_temperature'),
                self.p('max_load'),
                adopt_existing_hold=self.p('adopt_existing_hold'),
                motor_speed_rad=math.radians(self.p('motor_speed_deg_s')),
                motor_acceleration=self.p('motor_acceleration'),
                temperature_warning=self.p('temperature_warning'),
                temperature_log=self.get_logger().warning,
                fast_joints=self.joints if fast else (),
                max_following_error_ticks=self.motion.following,
            )
            self.positions = self.bus.read()
        if self.p('status_output') and not self.dry_run:
            path = Path(self.p('status_output')).expanduser()
            if path.is_file():
                try:
                    saved = json.loads(path.read_text())
                    if saved.get('dry_run') is False and type(saved.get('return_origin')) is int:
                        self.return_origin = saved['return_origin']
                        self.return_pose = saved.get('return_pose') or saved['positions']
                except (KeyError, ValueError, OSError):
                    self.get_logger().warning('Cannot load previous wrist position')
        self.configured = True
        self.mode = 'disabled'

    def clear_target(self):
        # Invalidate every outstanding reply across operator/gesture/thermal transitions.
        self.generation = time.monotonic_ns()
        self.sample = 0
        self.reply = self.plan = None
        self.stall_watch = {}
        self.no_progress = []

    def tracking_state(self):
        self.sample = time.monotonic_ns()
        active = self.tracking and self.enabled and not (self.reservation or self.gesture or self.fault)
        zero = self.mount.get('encoder_zero', 2048)
        bounds = [self.motion.effective_bounds(n) if self.motion.anchor else self.bounds[n] for n in self.joints]
        return TrackingState(
            generation=self.generation,
            sample=self.sample,
            mode=self.mode if active else 'disabled',
            positions=[float(self.positions[n]) for n in JOINTS],
            encoder_zero=[float(zero[n] if isinstance(zero, dict) else zero) for n in JOINTS],
            origin_rpy=[v for n in JOINTS for v in self.origins[n]],
            optical_axis=list(map(float, self.basis_axis)),
            sensor_up=list(map(float, self.basis_up)),
            joints=list(self.joints),
            goal=[float((self.motion.goal or self.positions)[n]) for n in self.joints],
            lower=[float(lo) for lo, _ in bounds],
            upper=[float(hi) for _, hi in bounds],
            blocked=[self.blocked_directions.get(n, 0.0) for n in self.joints],
            pan_velocity=float(self.motion.velocity[self.joints.index('shoulder_pan')]),
            speed=self.motion.speed,
            **{
                name: self.p(name)
                for name in (
                    'gain',
                    'min_confidence',
                    'target_timeout',
                    'prediction_timeout',
                    'center_tolerance_px',
                    'resume_tolerance_px',
                    'search_span_deg',
                    'search_timeout',
                )
            },
        )

    def on_command(self, cmd):
        if (
            not self.sample
            or cmd.sample != self.sample
            or cmd.generation != self.generation
            or not cmd.tracker_id
            or not self.configured
            or self.reservation
            or self.gesture
        ):
            return
        # A dead DDS publisher may remain in discovery. Compare actual replies.
        previous = self.reply or self.plan
        if previous and previous.tracker_id != cmd.tracker_id:
            self.clear_target()
            return
        if self.reply is not None:
            return
        if (
            cmd.joints != self.joints
            or len(cmd.velocity) != len(self.joints)
            or cmd.mode
            not in (
                'holding',
                'centered',
                'tracking',
                'limited',
                'predicting',
                'searching',
                'sound_search',
                'averted',
            )
            or not all(math.isfinite(v) and abs(v) <= self.motion.speed + 1e-9 for v in cmd.velocity)
            or not set(cmd.limited).issubset(self.joints)
            or len(cmd.error_px) not in (0, 2)
            or not all(map(math.isfinite, cmd.error_px))
        ):
            return
        if cmd.mode in ('centered', 'holding', 'averted') and any(cmd.velocity):
            return
        if cmd.mode in ('tracking', 'centered', 'limited') and cmd.stable_targets < 3:
            return
        if cmd.mode in ('searching', 'sound_search'):
            lo, hi = self.motion.effective_bounds('shoulder_pan') if self.motion.anchor else (0, 0)
            if not lo <= cmd.pan_lower < cmd.pan_upper <= hi or cmd.can_yield:
                return
            if cmd.mode == 'sound_search' and ('elbow_flex' not in self.joints or self.sound_elbow < 0):
                return
            for name, speed in zip(cmd.joints, cmd.velocity, strict=True):
                if not speed or name == 'shoulder_pan':
                    continue
                if cmd.mode != 'sound_search' or name != 'elbow_flex':
                    return
                lo, hi = self.motion.effective_bounds(name)
                if not lo <= self.sound_elbow <= hi or speed * (self.sound_elbow - self.positions[name]) <= 0:
                    return
        self.reply = cmd

    def tracker_ready(self):
        cmd = self.reply or self.plan
        return bool(cmd and 0 <= time.monotonic_ns() - cmd.sample < 150_000_000)

    def tracking_step(self, now, dt):
        cmd = self.plan
        if cmd is None:
            if self.mode not in ('holding', 'averted'):
                self.hold()
            return
        if cmd.mode in ('holding', 'centered', 'averted') or (cmd.mode == 'predicting' and not any(cmd.velocity)):
            if self.mode not in ('holding', 'centered', 'averted'):
                self.hold()
            self.mode = cmd.mode
            return
        if cmd.reset_velocity or (cmd.mode in ('searching', 'sound_search') and self.mode != cmd.mode):
            self.hold()
        velocity = np.array(cmd.velocity)
        if self.motion.speed > self.base_speed:
            # Search, prediction and thermal warnings always use the original trajectory.
            hot = self.bus is not None and any(
                h['temperature'] >= self.p('temperature_warning') for h in self.bus.health.values()
            )
            slow = cmd.mode != 'tracking' or cmd.stable_targets < 3 or hot
            if slow:
                velocity = np.clip(velocity, -self.base_speed, self.base_speed)
            # Do not coast at the boosted speed after loss or a change of direction.
            fast = np.abs(self.motion.velocity) > self.base_speed
            if (slow and fast.any()) or np.any(fast & (self.motion.velocity * velocity < 0)):
                self.motion.stop(self.positions)
        for i, name in enumerate(self.joints):
            blocked = self.blocked_directions.get(name, 0)
            if velocity[i] * blocked < 0:
                self.blocked_directions.pop(name)
            elif blocked:
                velocity[i] = 0.0
        goal = self.motion.step(velocity, self.positions, dt)
        if cmd.mode == 'sound_search':
            joint = 'elbow_flex'
            if joint in self.joints:
                lo, hi = sorted((self.positions[joint], self.sound_elbow))
                goal[joint] = self.motion.goal[joint] = float(np.clip(goal[joint], lo, hi))
        if cmd.mode in ('searching', 'sound_search'):
            pan = 'shoulder_pan'
            # A sector may only shorten the step, never force a jump to its edge.
            lower = min(cmd.pan_lower, self.positions[pan])
            upper = max(cmd.pan_upper, self.positions[pan])
            goal[pan] = self.motion.goal[pan] = float(np.clip(goal[pan], lower, upper))
        self.motion.limited = sorted(set(self.motion.limited) | set(cmd.limited))
        self.command_velocity = {n: math.degrees(v) for n, v in zip(self.joints, velocity, strict=True)}
        self.mode = cmd.mode
        self.check_progress(goal, now)
        if self.bus:
            self.bus.command(goal)
        else:
            self.positions = goal

    def check_progress(self, goal, now):
        self.no_progress = []
        for name in self.joints:
            expected = (
                abs(goal[name] - self.positions[name]) >= max(10, 0.75 * self.motion.following)
                and abs(self.command_velocity.get(name, 0)) >= 0.25
            )
            previous = self.stall_watch.get(name)
            if not expected or previous is None or abs(self.positions[name] - previous[1]) >= 2:
                self.stall_watch[name] = (now, self.positions[name])
                continue
            elapsed = now - previous[0]
            if elapsed >= 1:
                self.no_progress.append(name)
            if elapsed >= self.p('stall_timeout'):
                self.blocked_directions[name] = float(np.sign(self.command_velocity[name]))
                goal[name] = self.motion.goal[name] = self.positions[name]
                self.motion.velocity[self.joints.index(name)] = 0
                self.stall_watch.pop(name, None)
                self.get_logger().warning(f'{name}: no progress; direction temporarily excluded from solve')

    def set_tracking(self, request, response):
        if (
            self.mode in COOLING
            or not self.enabled
            or self.reservation
            or self.gesture
            or (request.data and not self.tracker_ready())
        ):
            response.message = 'operator disabled, tracker absent or gesture running'
            return response
        resume = request.data and self.mode == 'averted'
        if self.tracking != request.data or resume:
            try:
                self.hold()
            except Exception as exc:
                self.fail(exc)
                response.message = self.fault
                return response
            self.clear_target()
            self.tracking = request.data
            if resume:
                self.mode = 'resume_tracking'
        response.success = True
        response.message = 'tracking' if self.tracking else 'gestures only'
        return response

    def operator_command(self, request, response):
        command = request.command
        if not request.session_id or not 0 <= time.time() - request.sent_at < 0.4:
            response.message = 'missing or stale console request'
            return response
        if self.operator and request.session_id != self.operator:
            response.message = 'another console owns the arm'
            return response
        if command != 'hold' and request.sent_at <= self.last_operator_stamp:
            response.message = 'replayed console request'
            return response
        self.last_operator_stamp = max(self.last_operator_stamp, request.sent_at)
        if self.operator and time.monotonic() - self.operator_seen > 0.6:
            self.set_enabled(SetBool.Request(data=False), SetBool.Response())
            response.message = 'console heartbeat expired'
            return response
        if command == 'heartbeat':
            response.success = self.enabled and self.operator == request.session_id
            if response.success:
                self.operator_seen = time.monotonic()
            response.message = self.fault or self.mode
            return response
        if command == 'return' and (
            self.enabled
            or self.return_origin is None
            or not self.p('allow_arm_hello')
            or self.p('range_mode') != 'operating'
        ):
            response.message = (
                'no interrupted wrist gesture'
                if self.return_origin is None
                else 'hold first (H)'
                if self.enabled
                else 'return unavailable'
            )
            return response
        if command not in ('track', 'gestures', 'hold', 'return'):
            response.message = 'unknown console command'
            return response
        if command == 'track' and not self.tracker_ready():
            response.message = 'tracker absent'
            return response
        if command == 'hold' or not self.enabled:
            self.set_enabled(SetBool.Request(data=command != 'hold'), response, recover=command == 'return')
            if response.success:
                self.tracking = command == 'track'
        else:
            self.set_tracking(SetBool.Request(data=command == 'track'), response)
        if response.success:
            self.operator = request.session_id if self.enabled else ''
            self.operator_seen = time.monotonic()
            if command == 'return':
                response.message = f'returning wrist to {self.return_origin}'
            else:
                response.message = (
                    'tracking'
                    if self.tracking
                    else 'gestures only'
                    if self.enabled
                    else 'disabled — удержание сохранено'
                    if self.bus and self.bus.armed
                    else 'disabled'
                )
        return response

    def hold(self):
        if self.bus is not None:
            self.positions = self.bus.read_positions()
        self.motion.stop(self.positions)
        if self.bus is not None and self.bus.armed:
            self.bus.command(self.motion.goal)
        self.command_velocity = {}
        self.stall_watch = {}
        self.no_progress = []
        self.mode = 'holding' if self.enabled else 'disabled'

    def set_enabled(self, request, response, *, recover=False):
        try:
            if not self.configured:
                raise RuntimeError('Motor driver is not configured')
            if self.fault:
                response.message = self.fault
                return response
            if not request.data and not self.enabled:
                response.success, response.message = True, 'disabled'
                return response
            if request.data:
                if self.mode in COOLING:
                    response.message = 'cooling'
                    return response
                if self.enabled:
                    response.success, response.message = True, 'already enabled'
                    return response
                if self.reservation:
                    raise RuntimeError('Arm is reserved')
                if self.bus is not None:
                    self.positions = self.bus.read()
                if recover:
                    if not self.return_pose or any(
                        abs(self.return_pose.get(n, -100) - v) > 10 for n, v in self.positions.items()
                    ):
                        response.message = 'arm moved since interruption; inspect before repositioning'
                        return response
                    gesture = WristGesture(
                        [],
                        self.positions[ROLL],
                        self.bounds[ROLL],
                        self.base_speed,
                        self.motion.acceleration,
                        self.motion.following,
                        time.monotonic(),
                        return_to=self.return_origin,
                    )
                elif self.return_origin is not None and abs(self.positions[ROLL] - self.return_origin) > 10:
                    response.message = 'unfinished gesture: inspect arm, R to return wrist first'
                    return response
                self.motion.reset(self.positions)  # refuses out-of-range startup
                if self.bus is not None:
                    self.bus.enable_hold(self.positions)
                self.enabled, self.mode = True, 'holding'
                self.tracking = self.with_tracker and not recover
                self.return_pose = None
                if recover:
                    self.gesture = gesture
                else:
                    self.return_origin = None
                self.blocked_directions.clear()
                self.last_tick = time.monotonic()
                self.clear_target()
                response.message = (
                    'enabled in simulation' if self.dry_run else 'holding; waiting for fresh stable face'
                )
            else:
                if self.gesture:
                    # H must stop at the current angle, never command a return sweep.
                    if self.bus:
                        self.positions = self.bus.read_positions()
                    self.motion.anchor[ROLL] = self.positions[ROLL]
                    if self.gesture.palm and self.gesture.palm.control:
                        self.motion.anchor['shoulder_lift'] = self.positions['shoulder_lift']
                    self.return_pose = dict(self.positions) if self.return_origin is not None else None
                self.gesture = None
                self.reservation = ''
                if self.mode in COOLING:
                    self.mode = 'cooling'
                else:
                    self.hold()
                    self.mode = 'disabled'
                self.set_fast_profile(False)
                self.enabled = False
                self.tracking, self.operator = False, ''
                self.clear_target()
                response.message = 'tracking disabled; servo holding torque preserved'
            response.success = True
        except Exception as exc:
            response.message = str(exc)
            if self.bus is not None and self.bus.armed:
                self.fail(exc)
        return response

    def can_yield(self):
        if (
            not self.configured
            or not self.enabled
            or self.mode in COOLING
            or self.gesture
            or not self.p('allow_arm_hello')
            or self.fault
        ):
            return False
        if not self.dry_run and (not self.operator or time.monotonic() - self.operator_seen > 0.6):
            return False
        if self.mode not in ('holding', 'centered') or self.motion.velocity.any():
            return False
        if self.bus and any(h['moving'] for h in self.bus.health.values()):
            return False
        if not self.tracking:
            return True
        return bool(
            self.plan
            and self.tracker_ready()
            and self.plan.can_yield
            and self.mode == self.plan.mode
            and not self.no_progress
            and (not self.reply or (self.reply.can_yield and self.reply.mode == self.mode))
        )

    def reserve(self, request, response):
        ticket = request.reservation_id
        response.message = 'driver disabled' if not self.enabled else 'tracking priority: ' + self.mode
        if not ticket:
            return response
        if request.acquire:
            if self.reservation or not self.can_yield():
                return response
            try:
                if self.bus and not self.bus.confirmed_stop(goal=self.motion.goal):
                    raise RuntimeError('Physical stop not confirmed')
            except Exception as exc:
                self.fail(exc)
                response.message = str(exc)
                return response
            self.clear_target()
            self.reservation = ticket
            self.mode = 'reserved'
            self.renewed = self.last_tick = time.monotonic()
            response.message = 'reserved'
        else:
            if self.gesture and self.gesture.palm and not self.gesture.palm.finished:
                response.message = 'palm motion still running'
                return response
            if (self.gesture and self.gesture.targets) or self.reservation != ticket:
                response.message = 'wrong owner or gesture still running'
                return response
            self.reservation = ''
            self.gesture = None
            self.clear_target()
            self.mode = 'holding' if self.enabled else 'disabled'
            response.message = 'released'
        response.success = True
        return response

    def set_fast_profile(self, active):
        if active == self.fast_profile:
            return
        if active:
            self.fast_profile = True  # restore even if speed readback fails
        if self.bus:
            self.bus.wrist_profile(active)
        if self.context.ok():
            self.control_timer.timer_period_ns = 20_000_000 if active else 50_000_000
        self.fast_profile = active

    def wrist_motion(self, request, response):
        response.status = 'rejected'
        if not self.enabled or self.fault or not self.reservation or self.reservation != request.reservation_id:
            response.message = self.fault or 'no matching active reservation'
            return response
        now = time.monotonic()
        if now - self.renewed > 1.0:
            response.status, response.message = 'unconfirmed', 'reservation expired'
            return response
        if self.gesture is None:
            try:
                if self.bus:
                    self.positions = self.bus.read()
                zero = self.mount.get('encoder_zero', 2048)
                self.gesture = WristGesture(
                    request.offsets_deg,
                    self.positions[ROLL],
                    self.motion.effective_bounds(ROLL),
                    self.wrist_speed,
                    self.motion.acceleration,
                    self.motion.following,
                    now,
                    fast=self.p('fast_arm_hello'),
                    neutral=zero[ROLL] if isinstance(zero, dict) else zero,
                )
                self.return_origin, self.return_pose = self.gesture.origin, None
                self.set_fast_profile(self.gesture.fast)
            except Exception as exc:
                if self.gesture is not None or not isinstance(exc, ValueError):
                    self.fail(exc)
                response.message = self.fault or str(exc)
                return response
        self.renewed = now
        response.status = 'running' if self.gesture.targets else ('simulated' if self.dry_run else 'completed')
        return response

    def palm_motion(self, request, response):
        response.status = 'rejected'
        now = time.monotonic()
        if (
            not self.hand_reach
            or not self.enabled
            or self.fault
            or not self.gesture
            or self.gesture.targets
            or not request.reservation_id
            or request.reservation_id != self.reservation
            or now - self.renewed > 1.0
        ):
            response.message = 'completed wave and live reservation required'
            return response
        stamp = self.get_clock().now().nanoseconds / 1e9
        if self.gesture.palm is None:
            self.gesture.palm = PalmReach(now, stamp)
        palm = self.gesture.palm
        self.renewed = now
        if palm.finished:
            response.status = 'simulated' if self.dry_run else 'completed'
            response.message = palm.result
        else:
            palm.observe(request.target, now, stamp)
            response.status = 'running'
        return response

    def palm_step(self, now, dt):
        palm = self.gesture.palm
        if palm.finished:
            return
        if self.bus and any(h['temperature'] >= self.p('temperature_warning') for h in self.bus.health.values()):
            palm.result = 'temperature_warning'
        goal = palm.advance(self, now, self.get_clock().now().nanoseconds / 1e9, dt)
        joints = palm.joints if palm.control else self.joints
        if self.mode != palm.phase and palm.phase in ('PalmReach', 'PalmPause', 'PalmReturn'):
            measured = [round(self.positions[n]) for n in joints]
            metric = ''
            if palm.control:
                tip, _, _ = palm.ik.pose(self.positions)
                metric = (
                    f' travel_mm={1000 * np.linalg.norm(tip - palm.ik.start):.0f}'
                    f' remaining_mm={1000 * np.linalg.norm(tip - palm.ik.target):.0f}'
                    f' planned_gap_mm={1000 * palm.ik.remaining:.0f}'
                    f' min_possible_gap_mm={1000 * palm.ik.min_gap:.0f}'
                )
            self.get_logger().info(
                f'{palm.phase} joints={joints} measured={measured} target={palm.destination.round().tolist()}{metric}'
            )
        if palm.control:
            # Keep the existing drift check against the last commanded lift.
            # On interruption, hold the measured shoulder instead of snapping home.
            if palm.result:
                self.motion.anchor['shoulder_lift'] = self.positions['shoulder_lift']
            elif goal is not None:
                self.motion.anchor['shoulder_lift'] = goal['shoulder_lift']
                self.motion.goal = dict(goal)
        self.mode = palm.phase
        if palm.result:
            if palm.phase != 'PalmWait':
                self.hold()
            self.mode = 'reserved'
            palm.finished = True
            measured = [round(self.positions[n]) for n in joints]
            self.get_logger().info(
                f'Palm motion: {palm.result} phase={palm.phase} detection={palm.last_status} measured={measured}'
            )
        elif goal is not None:
            if self.bus:
                self.bus.command(goal)
            else:
                self.positions = dict(goal)

    def gesture_step(self, now, dt):
        running = self.gesture and self.gesture.targets
        recovery = not self.reservation
        if not recovery and now - self.renewed > 1.0:
            if self.gesture and self.gesture.palm and not self.gesture.palm.finished:
                raise RuntimeError('Palm motion lost controller heartbeat')
            if running:
                raise RuntimeError('ArmHello lost controller heartbeat')
            self.reserve(ReserveArm.Request(reservation_id=self.reservation), ReserveArm.Response())
            return
        if running:
            self.mode = 'WristReturn' if recovery else 'ArmHello'
            target = self.gesture.targets[0]
            self.motion.goal[ROLL] = self.gesture.step(self.positions[ROLL], dt, now)
            if self.bus:
                self.bus.command(self.motion.goal)
            else:
                self.positions = dict(self.motion.goal)
            if not self.gesture.targets or target != self.gesture.targets[0]:
                self.get_logger().info(
                    f'{self.mode} target={target} measured={self.positions[ROLL]} '
                    f'elapsed={now - self.gesture.started:.3f}s'
                )
            if not self.gesture.targets:
                self.set_fast_profile(False)
                self.motion.anchor[ROLL] = self.gesture.origin
                self.return_origin = self.return_pose = None
                if recovery:
                    self.gesture = None
                    self.set_enabled(SetBool.Request(data=False), SetBool.Response())
        elif self.gesture and self.gesture.palm:
            self.palm_step(now, dt)
        else:
            self.mode = 'reserved'

    def fail(self, exc):
        if self.gesture and self.return_origin is not None:
            self.return_pose = dict(self.positions)
        self.gesture = None
        self.reservation = ''
        self.tracking, self.operator = False, ''
        self.fault = str(exc)
        self.enabled = False
        self.clear_target()
        try:
            if self.bus is not None:
                self.bus.hold()
                if self.bus.armed:
                    self.motion.goal = dict(self.bus.last_written_goal)
        except Exception as stop_error:
            self.fault += '; hold NOT confirmed: ' + str(stop_error)
        try:
            self.set_fast_profile(False)
        except Exception as profile_error:
            self.fault += '; wrist profile NOT restored: ' + str(profile_error)
        self.mode = 'fault'
        self.get_logger().error(self.fault)
        try:
            self.publish_state(time.monotonic())
        except Exception:
            self.status.publish(String(data=json.dumps(dict(mode='fault', enabled=False, fault=self.fault))))

    def thermal_pause(self, now):
        hottest = max(self.bus.health, key=lambda n: self.bus.health[n]['temperature'])
        temp = self.bus.health[hottest]['temperature']
        if self.mode not in COOLING:
            if temp < self.p('max_temperature'):
                return False
            if self.gesture:
                raise RuntimeError(f'{hottest}: overtemperature during wrist motion ({temp} C)')
            self.reservation = ''
            self.clear_target()
            if self.enabled:
                self.bus.hold()
                self.motion.stop(self.positions)
                self.motion.goal = dict(self.bus.last_written_goal)
                self.command_velocity = {}
            self.mode, self.cooled_since = 'cooling', None
            self.get_logger().warning(f'Cooling: {hottest} {temp} C')
        if self.enabled and (not self.operator or any(not h['torque'] for h in self.bus.health.values())):
            raise RuntimeError('Lost operator or torque during cooling')
        if temp >= self.p('temperature_warning'):
            self.mode, self.cooled_since = 'cooling', None
            return True
        if self.cooled_since is None:
            self.cooled_since = now
        if now - self.cooled_since < 30:
            return True
        if self.enabled:
            if any(abs(self.positions[n] - v) > 25 for n, v in self.motion.goal.items()):
                raise RuntimeError('Pose changed during cooling')
            if self.tracking and now - self.cooled_since < 34:
                self.mode = 'resuming'
                return True
            if any(h['moving'] for h in self.bus.health.values()):
                raise RuntimeError('Arm moving after cooling')
            self.blocked_directions.clear()
        self.clear_target()
        self.mode = 'holding' if self.enabled else 'disabled'
        self.get_logger().info(f'Cooling finished: {self.mode}')
        return True

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        if not self.configured:
            if now - self.last_publish > 0.5:
                self.status.publish(
                    String(data=json.dumps(dict(mode=self.mode, enabled=False, dry_run=self.dry_run)))
                )
                self.last_publish = now
            return
        try:
            if self.bus is not None:
                self.positions = self.bus.read(monitor_temperature=True)
            read_end = time.monotonic()
            if self.enabled and self.operator and now - self.operator_seen > 0.6:
                self.set_enabled(SetBool.Request(data=False), SetBool.Response())
                return
            if self.enabled and not self.fault:
                if self.bus and any(not h['torque'] for h in self.bus.health.values()):
                    raise RuntimeError('Lost servo torque while enabled')
                if dt > 0.15:
                    read, control, publish = self.last_cycle
                    raise RuntimeError(
                        f'Control loop watchdog exceeded 150 ms ({dt * 1000:.1f} ms) '
                        f'previous_ms: read={read:.1f} control={control:.1f} publish={publish:.1f} '
                        f'between={max(0, dt * 1000 - read - control - publish):.1f}'
                    )
                for name, (lower, upper) in self.bounds.items():
                    if not lower <= self.positions[name] <= upper:
                        raise RuntimeError(f'{name} crossed safe bounds')
                    if name == ROLL and self.gesture and self.gesture.targets:
                        continue
                    if name not in self.joints and abs(self.positions[name] - self.motion.anchor[name]) > 25:
                        raise RuntimeError(f'Non-tracking joint drifted: {name}')
            paused = self.bus and not self.fault and self.thermal_pause(now)
            # Exactly one reply to the previous tick, never replay a velocity.
            if self.with_tracker:
                if self.reply and self.tracker_ready():
                    self.plan = self.reply
                    self.reply = None
                elif self.plan or self.reply:
                    self.clear_target()
            if self.enabled and not self.fault and not paused:
                if self.reservation or self.gesture:
                    self.gesture_step(now, dt)
                elif self.tracking:
                    self.tracking_step(now, dt)
            control_end = time.monotonic()
            if self.with_tracker and not self.fault:
                self.feedback.publish(self.tracking_state())
            if now - self.last_publish > 0.1:
                self.publish_state(now)
                self.last_publish = now
            self.last_cycle = (
                (read_end - now) * 1000,
                (control_end - read_end) * 1000,
                (time.monotonic() - control_end) * 1000,
            )
        except Exception as exc:
            if not self.fault:
                self.fail(exc)

    def publish_state(self, now):
        world = wrist_rotation(
            self.positions,
            self.origins,
            self.mount.get('encoder_zero', 2048),
            self.mount.get('encoder_resolution', 4096),
        )
        score, projection = vertical_score(world, self.basis_axis, self.basis_up)
        self.orientation.update(score, projection, now)
        telemetry = dict(
            ok=not bool(self.fault),
            stamp=time.time(),
            flip_180=self.orientation.flip,
            score=score,
            gravity_projection=projection,
            raw=self.positions,
        )
        if self.p('orientation_output') and not self.dry_run:
            write_telemetry(self.p('orientation_output'), telemetry)
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = list(self.positions)
        zero = self.mount.get('encoder_zero', 2048)
        state.position = [
            (self.positions[n] - (zero[n] if isinstance(zero, dict) else zero)) * 2 * math.pi / 4096
            for n in state.name
        ]
        self.joint_states.publish(state)
        t = self.plan
        loss = {}
        if t and t.loss_json:
            with suppress(ValueError, RecursionError):
                parsed = json.loads(t.loss_json)
                if isinstance(parsed, dict):
                    loss = parsed
        data = dict(
            tracking_enabled=self.tracking,
            mode=self.mode,
            enabled=self.enabled,
            dry_run=self.dry_run,
            fault=self.fault,
            reserved=bool(self.reservation),
            positions=self.positions,
            anchor=self.motion.anchor,
            return_origin=self.return_origin,
            return_pose=self.return_pose,
            wrist_target=self.gesture.targets[0] if self.gesture and self.gesture.targets else None,
            goal=self.motion.goal,
            stable_targets=t.stable_targets if t else 0,
            limited_joints=self.motion.limited,
            range_mode=self.p('range_mode'),
            error_px=list(t.error_px) if t and t.error_px else None,
            tracking_speed_limit_deg_s=math.degrees(self.motion.speed),
            tracking_joints=self.joints,
            command_velocity_deg_s=self.command_velocity,
            no_progress=self.no_progress,
            tracker_ready=self.tracker_ready(),
            blocked_directions=self.blocked_directions,
            last_loss=loss,
            written_goal=self.bus.last_written_goal if self.bus else {},
            write_counts=self.bus.write_counts if self.bus else {},
            temperature_warnings=[
                n for n, h in self.bus.health.items() if h['temperature'] >= self.p('temperature_warning')
            ]
            if self.bus
            else [],
            operating_bounds=self.bounds,
            health=self.bus.health if self.bus else {},
            orientation=telemetry,
            stamp=time.time(),
        )
        data['search_phase'] = t.search_phase if t and t.search_phase >= 0 else None
        self.write_status(data)
        self.status.publish(String(data=json.dumps(data)))

    def write_status(self, data):
        if self.p('status_output'):
            write_telemetry(self.p('status_output'), data)

    def destroy_node(self):
        if self.bus is not None:
            try:
                if self.bus.armed:
                    stopped = self.bus.confirmed_stop()
                    self.set_fast_profile(False)
                    message = 'Exiting with torque preserved; stop confirmed=' + str(stopped)
                    if self.context.ok():
                        self.get_logger().warning(message)
                    else:
                        print(message, flush=True)
            except Exception as exc:
                message = 'Shutdown hold NOT confirmed: ' + str(exc)
                if self.context.ok():
                    self.get_logger().error(message)
                else:
                    print(message, flush=True)
            finally:
                self.bus.close()
        if self.configured and self.p('status_output'):
            try:
                path = Path(self.p('status_output')).expanduser()
                data = json.loads(path.read_text()) if path.exists() else {}
                data.update(mode='stopped', enabled=False, stamp=time.time())
                self.write_status(data)
            except (OSError, ValueError):
                pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    driver = MotorDriverNode()
    try:
        rclpy.spin(driver)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        driver.destroy_node()
        rclpy.try_shutdown()
