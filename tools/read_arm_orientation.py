"""Read-only follower telemetry; stop before starting another serial controller.

Requires numpy and feetech-servo-sdk in the selected Python environment.
Only Present_Position reads are sent. Motor setup/calibration is never performed.
"""

import argparse
import json
import signal
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import scservo_sdk as sdk

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from soarm_control.utils.telemetry import write_telemetry
from soarm_control.utils.wrist_orientation import (
    JOINTS,
    BinaryFlip,
    unit_vector,
    vertical_score,
    wrist_rotation,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='Follower serial device')
    parser.add_argument('--output', required=True, help='Local telemetry JSON path')
    parser.add_argument('--mount', required=True, help='Camera mounting configuration JSON')
    parser.add_argument(
        '--urdf', type=Path, default=Path(__file__).resolve().parents[1] / 'config/so101_new_calib.urdf'
    )
    parser.add_argument('--baudrate', type=int, default=1000000)
    parser.add_argument('--hz', type=float, default=10)
    args = parser.parse_args()
    if not 0 < args.hz <= 100:
        parser.error('--hz must be in (0,100]')
    config = json.loads(Path(args.mount).read_text())
    root = ET.parse(args.urdf)
    origins = {
        name: list(map(float, root.find(f"joint[@name='{name}']/origin").get('rpy').split())) for name in JOINTS
    }
    optical_axis = unit_vector(config['optical_axis_in_gripper'])
    sensor_up = unit_vector(config['sensor_up_in_gripper'])
    # Validate that the mounting vectors span a usable image plane.
    vertical_score(np.eye(3), optical_axis, sensor_up)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    port = sdk.PortHandler(args.port)
    handler = sdk.PacketHandler(0)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    state = BinaryFlip(initial=config.get('initial_flip', False))
    try:
        if not port.openPort() or not port.setBaudRate(args.baudrate):
            raise RuntimeError('Cannot open follower port')
        port.ser.exclusive = True
        while not stopping:
            started = time.monotonic()
            try:
                raw = {}
                for mid, name in enumerate(JOINTS, 1):
                    value, comm, error = handler.read2ByteTxRx(port, mid, 56)
                    if comm != sdk.COMM_SUCCESS or error:
                        raise RuntimeError(f'{name}: communication={comm}, servo_error={error}')
                    raw[name] = value
                world = wrist_rotation(
                    raw, origins, config.get('encoder_zero', 2048), config.get('encoder_resolution', 4096)
                )
                score, projection = vertical_score(world, optical_axis, sensor_up)
                state.update(score, projection, started)
                data = dict(
                    ok=True,
                    stamp=time.time(),
                    flip_180=state.flip,
                    score=score,
                    raw=raw,
                    gravity_projection=projection,
                )
            except Exception as exc:
                # Restart dwell on the next valid observation after a read failure.
                state.since = None
                data = dict(ok=False, stamp=time.time(), flip_180=state.flip, error=str(exc))
            write_telemetry(output, data)
            time.sleep(max(0, 1 / args.hz - (time.monotonic() - started)))
    finally:
        port.closePort()


if __name__ == '__main__':
    main()
