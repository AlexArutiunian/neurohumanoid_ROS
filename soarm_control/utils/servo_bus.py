"""One exclusive STS3215 bus owner. No motor configuration or EEPROM writes."""

import fcntl
import math
import termios
import time


def tracking_limit(base_speed):
    return min(2 * base_speed, math.radians(24))


class ServoBus:
    def __init__(
        self,
        port,
        calibration,
        speed_rad,
        min_voltage,
        max_voltage,
        max_temperature=60,
        max_load=400,
        adopt_existing_hold=False,
        motor_speed_rad=None,
        motor_acceleration=254,
        max_following_error_ticks=None,
        fast_joints=(),
        temperature_warning=50,
        temperature_log=None,
    ):
        import scservo_sdk as sdk

        self.sdk = sdk
        self.port = sdk.PortHandler(port)
        self.handler = sdk.PacketHandler(0)
        self.calibration = calibration
        self.speed_rad = speed_rad
        self.motor_speed_rad = speed_rad if motor_speed_rad is None else motor_speed_rad
        self.fast_joints = set(fast_joints)
        if not self.fast_joints.issubset({'shoulder_pan', 'elbow_flex', 'wrist_flex'}):
            raise ValueError('Fast tracking is restricted to tracking axes')
        self.motor_acceleration = motor_acceleration
        self.following = (
            max(5, speed_rad * 4096 / (2 * math.pi) * 0.35)
            if max_following_error_ticks is None
            else max_following_error_ticks
        )
        if not speed_rad <= self.motor_speed_rad <= math.radians(20) or not 1 <= motor_acceleration <= 254:
            raise ValueError('Invalid native motor profile; speed must cover trajectory and stay <=20 deg/s')
        self.min_voltage, self.max_voltage = min_voltage, max_voltage
        self.max_temperature, self.max_load = max_temperature, max_load
        self.temperature_warning = temperature_warning
        self.temperature_log = temperature_log
        self.firmware_limits = {}
        self.spike_at = {}
        self.health = {}
        self.last_health = 0
        self.armed = False
        self.positions = None
        self.last_read = 0
        self.last_written_goal = {}
        self.write_counts = {n: 0 for n in calibration}
        try:
            if not self.port.openPort() or not self.port.setBaudRate(1000000):
                raise RuntimeError('Cannot open servo bus')
            self.port.ser.exclusive = True
            fcntl.ioctl(self.port.ser.fileno(), termios.TIOCEXCL)
            for name, cfg in calibration.items():
                if self.read_register(name, 3, 2) != 777:
                    raise RuntimeError(f'{name}: this driver supports verified STS3215 model 777 only')
                firmware_temperature = self.read_register(name, 13, 1)
                self.firmware_limits[name] = firmware_temperature
                if max_temperature > firmware_temperature - 10:
                    raise RuntimeError(f'{name}: software temperature limit must stay 10 C below firmware limit')
                if self.read_register(name, 33, 1) != 0:
                    raise RuntimeError(f'{name}: only position mode is supported')
                encoded = self.read_register(name, 31, 2)
                offset = -(encoded & 0x7FF) if encoded & 0x800 else encoded
                if offset != cfg['homing_offset']:
                    raise RuntimeError(f'{name}: motor homing offset differs from calibration file')
                torque = self.read_register(name, 40, 1)
                if torque:
                    if not adopt_existing_hold:
                        raise RuntimeError(
                            f'{name}: torque already enabled; explicit adopt_existing_hold required'
                        )
                    current = self.read_register(name, 56, 2)
                    goal = self.read_register(name, 42, 2)
                    # Loaded position servos can settle a few encoder counts
                    # short. Still require Moving=0 and two stable readings.
                    if self.read_register(name, 66, 1) or abs(current - goal) > min(12, self.following):
                        raise RuntimeError(f'{name}: existing motion or distant target; refusing takeover')
            self.read()
            if adopt_existing_hold:
                before = dict(self.positions)
                time.sleep(0.05)
                after = self.read()
                if max(abs(after[n] - before[n]) for n in after) > 2:
                    raise RuntimeError('Existing arm hold is not stationary')
        except Exception:
            self.close()
            raise

    def read_register(self, name, address, size):
        mid = self.calibration[name]['id']
        fn = self.handler.read2ByteTxRx if size == 2 else self.handler.read1ByteTxRx
        value, comm, error = fn(self.port, mid, address)
        if comm != self.sdk.COMM_SUCCESS or error:
            raise RuntimeError(f'{name}: register {address}, communication={comm}, servo_error={error}')
        return value

    def write_register(self, name, address, value, size):
        mid = self.calibration[name]['id']
        fn = self.handler.write2ByteTxRx if size == 2 else self.handler.write1ByteTxRx
        comm, error = fn(self.port, mid, address, int(value))
        if comm != self.sdk.COMM_SUCCESS or error:
            raise RuntimeError(f'{name}: write {address}, communication={comm}, servo_error={error}')

    def read_positions(self):
        result = {name: self.read_register(name, 56, 2) for name in self.calibration}
        if any(not 0 <= v <= 4095 for v in result.values()):
            raise RuntimeError('Unexpected signed or multiturn encoder position')
        self.positions, self.last_read = result, time.monotonic()
        return dict(result)

    def check_temperature(self, name, raw, previous):
        # Only an isolated jump from a recent cool sample can be a bad packet.
        now = time.monotonic()
        if (
            raw >= self.firmware_limits[name]
            or previous is None
            or not 0 < previous < self.temperature_warning
            or now - self.last_health > 0.45
            or now - self.spike_at.get(name, -math.inf) < 30
        ):
            return raw
        # STS: read temperature alone, then the voltage/temperature pair again.
        # No new motion command can be issued during these synchronous checks.
        direct = self.read_register(name, 63, 1)
        pair = self.read_register(name, 62, 2)
        if not self.min_voltage <= (pair & 255) / 10.0 <= self.max_voltage or self.read_register(name, 65, 1):
            raise RuntimeError(f'{name}: unsafe telemetry during temperature check')
        repeat = pair >> 8
        normal = (previous, direct, repeat)
        isolated = min(normal) > 0 and max(normal) < self.temperature_warning and max(normal) - min(normal) <= 2
        if isolated:
            self.spike_at[name] = now
        if self.temperature_log:
            self.temperature_log(
                f'{name} temperature C: previous={previous} raw={raw} direct={direct} '
                f'repeat={repeat} isolated={isolated}'
            )
        return max(direct, repeat) if isolated else max(raw, direct, repeat)

    def read(self, *, monitor_temperature=False):
        result = self.read_positions()
        if time.monotonic() - self.last_health > 0.2:
            for name in self.calibration:
                # Adjacent voltage and temperature bytes in one STS reply.
                supply = self.read_register(name, 62, 2)
                voltage, temperature = (supply & 255) / 10.0, supply >> 8
                load = self.read_register(name, 60, 2) & 0x3FF
                status = self.read_register(name, 65, 1)
                previous = self.health.get(name, {}).get('temperature')
                self.health[name] = dict(
                    voltage=voltage,
                    temperature=temperature,
                    load=load,
                    status=status,
                    motor_goal=self.read_register(name, 42, 2),
                    torque=self.read_register(name, 40, 1),
                    moving=self.read_register(name, 66, 1),
                )
                if not self.min_voltage <= voltage <= self.max_voltage or load >= self.max_load or status:
                    raise RuntimeError(f'{name}: unsafe telemetry {self.health[name]}')
                if monitor_temperature and temperature >= self.max_temperature:
                    health = self.health[name]
                    health['temperature_raw'] = temperature
                    health['temperature'] = self.check_temperature(name, temperature, previous)
            self.last_health = time.monotonic()
        if not monitor_temperature:
            for name, health in self.health.items():
                if health['temperature'] >= self.max_temperature:
                    raise RuntimeError(f'{name}: unsafe telemetry {health}')
        return dict(result)

    def enable_hold(self, positions):
        if time.monotonic() - self.last_read > 0.15:
            raise RuntimeError('Cannot enable with stale motor telemetry')
        before = self.read()
        time.sleep(0.05)
        after = self.read()
        if max(abs(after[n] - before[n]) for n in after) > 2:
            raise RuntimeError('Arm is moving; support it motionless before enabling')
        for name, cfg in self.calibration.items():
            if (
                not cfg['range_min'] <= positions[name] <= cfg['range_max']
                or abs(positions[name] - self.positions[name]) > 2
            ):
                raise RuntimeError(f'{name}: enable target must equal measured position within calibration')
        try:
            for name in self.calibration:
                limit = self.motor_speed_rad
                if name in self.fast_joints:
                    limit = max(limit, tracking_limit(self.speed_rad))
                speed = max(1, round(limit * 4096 / math.tau))
                # Same documented SRAM acceleration used by the installed
                # working LeRobot driver. Trajectory slew remains host-bounded.
                self.write_register(name, 41, self.motor_acceleration, 1)
                self.write_register(name, 46, speed, 2)
                if name in self.fast_joints and self.read_register(name, 46, 2) != speed:
                    raise RuntimeError(f'{name}: tracking speed readback mismatch')
                self.write_register(name, 42, positions[name], 2)
                self.last_written_goal[name] = round(positions[name])
            for name in self.calibration:
                self.write_register(name, 40, 1, 1)
            # Cached health predates the torque writes. Force readback on the next tick.
            self.last_health = 0.0
            self.armed = True
        except Exception:
            # Never drop partially enabled joints automatically.
            self.armed = True
            raise

    def wrist_profile(self, fast):
        # Temporary RAM speed only. All other joints keep the tracking profile.
        if not self.armed:
            raise RuntimeError('Wrist speed change requires an active operator')
        speed = math.radians(85) if fast else self.motor_speed_rad
        ticks = max(1, round(speed * 4096 / math.tau))
        self.write_register('wrist_roll', 46, ticks, 2)
        if self.read_register('wrist_roll', 46, 2) != ticks:
            raise RuntimeError('Wrist speed readback mismatch')

    def command(self, goal):
        if not self.armed:
            raise RuntimeError('Servo writes require explicit enable')
        if time.monotonic() - self.last_read > 0.15:
            raise RuntimeError('Motor telemetry stale')
        for name, cfg in self.calibration.items():
            value = round(goal[name])
            if not cfg['range_min'] <= value <= cfg['range_max']:
                raise RuntimeError(f'{name}: command outside calibrated range')
            if abs(value - self.positions[name]) > math.ceil(self.following) + 1:
                raise RuntimeError(f'{name}: command too far from measured position')
        for name in self.calibration:
            value = round(goal[name])
            if self.last_written_goal.get(name) != value:
                self.write_register(name, 42, value, 2)
                self.last_written_goal[name] = value
                self.write_counts[name] += 1

    def hold(self):
        if not self.armed:
            return
        self.command(self.read_positions())

    def confirmed_stop(self, tolerance=5, timeout=1.0, goal=None):
        if not self.armed:
            return False
        if goal is None:
            self.hold()
        else:
            self.command(goal)
        last, stable = self.read_positions(), 0
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.04)
            current = self.read_positions()
            stable = stable + 1 if max(abs(current[n] - last[n]) for n in current) <= tolerance else 0
            last = current
            if stable >= 3:
                return True
        return False

    def close(self):
        # Servo torque is intentionally preserved. Releasing it can drop the arm.
        try:
            if self.port.is_open:
                self.port.closePort()
        except Exception:
            pass
