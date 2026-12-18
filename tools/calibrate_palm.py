"""Read-only SO101 hand-eye calibration against one stationary ArUco marker."""

import argparse
import json
import sys
import time
import xml.etree.ElementTree as ET
from itertools import combinations
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from soarm_control.utils.palm_ik import JOINTS, forward  # noqa: E402

ARUCO = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
SQUARE = np.array([[-0.5, -0.5, 0], [0.5, -0.5, 0], [0.5, 0.5, 0], [-0.5, 0.5, 0]])


def marker_pose(frame, k, distortion):
    corners, ids, _ = cv2.aruco.ArucoDetector(ARUCO).detectMarkers(frame)
    if ids is None or ids.ravel().tolist() != [7]:
        raise ValueError('Покажи одну метку 7 целиком')
    pts = corners[0].reshape(4, 2)
    if abs(cv2.contourArea(pts)) < 80**2:
        raise ValueError('Метка слишком мелкая')
    cv2.cornerSubPix(frame, pts, (4, 4), (-1, -1), (3, 30, 0.01))
    ok, r, t = cv2.solvePnP(SQUARE, pts, k, distortion)
    if (
        not ok
        or t[2, 0] <= 0
        or np.max(np.abs(cv2.projectPoints(SQUARE, r, t, k, distortion)[0].reshape(4, 2) - pts)) > 1.5
    ):
        raise ValueError('Ненадёжная оценка положения метки')
    return cv2.Rodrigues(r)[0], t[:, 0]


def fit(samples, tip, marker_mm=None):
    # G_i X C_i is constant. Relative rotations determine X independently of marker size.
    if len(samples) < 8:
        raise ValueError('Нужно минимум восемь разных поз')
    g, p, c, t = map(np.asarray, zip(*samples, strict=True))
    for r in (g, c):
        if (
            r.shape != (len(samples), 3, 3)
            or not np.allclose(r.swapaxes(1, 2) @ r, np.eye(3), atol=1e-6)
            or not np.allclose(np.linalg.det(r), 1)
        ):
            raise ValueError('Некорректная матрица поворота')
    if p.shape != (len(samples), 3) or t.shape != p.shape or not np.isfinite([p, t]).all():
        raise ValueError('Некорректные координаты')
    a, b = [], []
    for i, j in combinations(range(len(g)), 2):
        a.append(cv2.Rodrigues(g[j].T @ g[i])[0][:, 0])
        b.append(cv2.Rodrigues(c[j] @ c[i].T)[0][:, 0])
    u, s, v = np.linalg.svd(np.array(a).T @ b)
    if s[1] < 0.15:
        raise ValueError('Нужны повороты вокруг разных осей')
    x = u @ np.diag([1, 1, np.linalg.det(u @ v)]) @ v
    # A measured black edge fixes scale independently of the robot's motion.
    mat = np.vstack([np.column_stack((r, -np.eye(3), r @ x @ q)) for r, q in zip(g, t, strict=True)])
    rhs = -p.ravel()
    if marker_mm is not None:
        if not 30 < marker_mm < 650:
            raise ValueError('Сторона метки должна быть больше 30 и меньше 650 мм')
        rhs = rhs - mat[:, 6] * (marker_mm / 1000)
        mat = mat[:, :6]
    sol, _, rank, sing = np.linalg.lstsq(mat, rhs, rcond=None)
    size = sol[6] if marker_mm is None else marker_mm / 1000
    error = np.linalg.norm((mat @ sol - rhs).reshape(-1, 3), axis=1)
    orient = g @ x @ c
    spread, i, j = max(
        (np.linalg.norm(cv2.Rodrigues(orient[i] @ orient[j].T)[0]), i, j)
        for i, j in combinations(range(len(g)), 2)
    )
    condition = sing[0] / sing[-1] if sing[-1] else float('inf')
    offset = x.T @ (tip - sol[:3])
    if (
        rank != mat.shape[1]
        or condition > 500
        or not 0.03 < size < 0.65
        or not 0.005 < np.linalg.norm(offset) < 0.3
        or not np.isfinite(error).all()
        or error.max() > 0.008
        or spread > np.radians(3)
    ):
        raise ValueError(
            f'Профиль отклонён. Сторона метки {size * 1000:.1f} мм (30–650), '
            f'разброс {error.max() * 1000:.1f} мм (до 8), {np.degrees(spread):.1f}° (до 3, позы {i + 1} и {j + 1}). '
            f'Смещение {np.linalg.norm(offset) * 1000:.1f} мм (5–300), ранг {rank}/{mat.shape[1]}, обусловленность {condition:.0f} (до 500).'
        )
    return dict(
        optical_axis_in_gripper=x[:, 2].tolist(),
        sensor_up_in_gripper=(-x[:, 1]).tolist(),
        tip_in_camera_m=offset.tolist(),
        samples=len(samples),
        marker_size_m=float(size),
        max_residual_m=float(error.max()),
        rotation_spread_deg=float(np.degrees(spread)),
    )


def camera_matrix(info, shape):
    h, w = shape
    if w * info.height != h * info.width:
        raise ValueError('Формат кадра не соответствует CameraInfo')
    k = np.array(info.k).reshape(3, 3).copy()
    scale = w / info.width
    k[:2] *= scale
    k[:2, 2] += (scale - 1) / 2
    return k


def capture(node, state, model):
    import rclpy

    def wait(predicate):
        deadline = time.monotonic() + 2
        while not predicate():
            if time.monotonic() > deadline:
                raise ValueError('Нет свежих данных ROS')
            rclpy.spin_once(node, timeout_sec=0.1)

    state.clear()
    wait(lambda: 'info' in state and 'arm' in state and 0 <= time.time() - state['arm']['stamp'] < 0.2)
    before = state['arm']
    state.pop('frame', None)
    wait(lambda: 'frame' in state)
    msg = state['frame']
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
    wait(lambda: state['arm']['stamp'] > stamp + 0.1)
    after = state['arm']
    if (
        not before['stamp'] - 0.06 <= stamp <= before['stamp'] + 0.4
        or after['stamp'] - stamp > 0.45
        or any(
            a.get('fault') or a.get('dry_run', True) or a['mode'] not in ('disabled', 'holding', 'centered')
            for a in (before, after)
        )
        or max(abs(before['positions'][j] - after['positions'][j]) for j in JOINTS) > 2
    ):
        raise ValueError('Нужна неподвижная поза и свежий кадр')
    frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
    info = state['info']
    if frame is None:
        raise ValueError('Размер снимка не соответствует CameraInfo')
    if msg.header.frame_id == 'wrist_camera_display_rot180_optical_frame':
        frame = cv2.rotate(frame, cv2.ROTATE_180)
    elif msg.header.frame_id != 'wrist_camera_display_rot0_optical_frame':
        raise ValueError('Неизвестная ориентация кадра')
    g, p, _ = forward(model, before['positions'])
    return g, p, *marker_pose(frame, camera_matrix(info, frame.shape), np.asarray(info.d))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--mount', type=Path)
    source.add_argument('--samples', type=Path, help='Пересчитать сохранённые позы без ROS и камеры')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--auto', action='store_true', help='Собирать неподвижные позы без Enter')
    parser.add_argument('--marker-mm', type=float, help='Сторона чёрного квадрата метки на экране в мм')
    args = parser.parse_args()
    if args.marker_mm is not None and not 30 < args.marker_mm < 650:
        parser.error('Сторона метки должна быть больше 30 и меньше 650 мм')
    root = ET.parse(ROOT / 'config/so101_new_calib.urdf')
    if args.samples:
        if args.auto:
            parser.error('--auto нельзя использовать с --samples')
        try:
            tip = np.fromstring(root.find("joint[@name='gripper_frame_joint']/origin").get('xyz'), sep=' ')
            profile = fit(json.loads(args.samples.read_text()), tip, args.marker_mm)
            with args.output.open('x') as out:
                json.dump(profile, out, indent=2)
            print(profile)
        except (ValueError, OSError, TypeError) as exc:
            raise SystemExit(str(exc)) from exc
        return
    path = args.output.with_suffix('.samples.json')
    if args.output.exists() or path.exists() or path == args.output:
        raise SystemExit('Файл уже существует. Выбери новое имя.')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from std_msgs.msg import String

    def coords(attr):
        return {
            n: np.fromstring(root.find(f"joint[@name='{n}']/origin").get(attr), sep=' ')
            for n in [*JOINTS, 'gripper_frame_joint']
        }

    model = SimpleNamespace(
        mount=json.loads(args.mount.read_text()), link_offsets=coords('xyz'), origins=coords('rpy')
    )
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    node = rclpy.create_node('palm_calibration_auto' if args.auto else 'palm_calibration')
    state, samples = {}, []
    node.create_subscription(
        String, '/loco/status', lambda m: state.update(arm=json.loads(m.data)), qos_profile_sensor_data
    )
    node.create_subscription(
        CameraInfo, '/camera/wrist/camera_info', lambda m: state.update(info=m), qos_profile_sensor_data
    )
    node.create_subscription(
        CompressedImage,
        '/camera/wrist/preview/compressed',
        lambda m: state.update(frame=m),
        qos_profile_sensor_data,
    )
    last_error = None
    try:
        while True:
            cmd = (
                ''
                if args.auto
                else input(
                    f'{len(samples)} поз. Enter — замер, U — убрать последний, S — расчёт, Q — выход > '
                ).lower()
            )
            try:
                if cmd == 'q':
                    break
                if cmd == 'u' and samples:
                    samples.pop()
                elif cmd == '':
                    sample = capture(node, state, model)
                    if any(
                        np.linalg.norm(a[0] - sample[0]) < 0.07 and np.linalg.norm(a[1] - sample[1]) < 0.01
                        for a in samples
                    ):
                        raise ValueError('Такая поза уже есть')
                    samples.append(sample)
                if cmd in ('', 'u'):
                    path.write_text(json.dumps([[v.tolist() for v in obs] for obs in samples]))
                    if args.auto:
                        print(f'{len(samples)} поз. Координаты сохранены.')
                        if len(samples) >= 8:
                            cmd = 's'
                if cmd == 's':
                    profile = fit(samples, model.link_offsets['gripper_frame_joint'], args.marker_mm)
                    with args.output.open('x') as out:
                        json.dump(profile, out, indent=2)
                    print(profile)
                    break
            except (ValueError, cv2.error) as exc:
                if not args.auto or str(exc) != last_error:
                    print(exc)
                last_error = str(exc)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
