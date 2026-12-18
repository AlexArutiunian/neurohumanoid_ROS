"""MediaPipe palm detector (OpenCV Zoo ONNX) and registered RGB-D geometry."""

from pathlib import Path

import cv2
import numpy as np


class PalmDetector:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.pose = cv2.dnn.readNetFromONNX(
            str(Path(path).with_name('handpose_estimation_mediapipe_2023feb.onnx'))
        )
        # Two anchors per 8-pixel cell and six per 16-pixel cell.
        self.anchors = np.array(
            [
                [(x + 0.5) / n, (y + 0.5) / n]
                for n, k in ((24, 2), (12, 6))
                for y in range(n)
                for x in range(n)
                for _ in range(k)
            ]
        )

    def detect(self, frame):
        h, w = frame.shape[:2]
        scale = max(w, h) / 192
        small = cv2.resize(frame, (round(w / scale), round(h / scale)))
        dy, dx = ((192 - n) // 2 for n in small.shape[:2])
        rgb = np.zeros((192, 192, 3), np.float32)
        rgb[dy : dy + small.shape[0], dx : dx + small.shape[1]] = small[:, :, ::-1] / 255.0
        self.net.setInput(rgb[None])
        raw, logits = sorted(self.net.forward(self.net.getUnconnectedOutLayersNames()), key=lambda x: -x.size)
        scores = 1 / (1 + np.exp(-np.clip(logits.ravel(), -50, 50)))
        ids = np.flatnonzero(scores > 0.65)
        if not len(ids):
            return []
        rows = raw[0, ids]
        sizes = rows[:, 2:4] * scale
        center = (self.anchors[ids] * 192 + rows[:, :2] - [dx, dy]) * scale
        boxes = np.column_stack((center - sizes / 2, sizes))
        keep = cv2.dnn.NMSBoxes(boxes.tolist(), scores[ids].tolist(), 0.65, 0.35)
        points = (rows[:, 4:].reshape(-1, 7, 2) + 192 * self.anchors[ids, None] - [dx, dy]) * scale
        return [(boxes[i], float(scores[ids[i]]), points[i]) for i in np.ravel(keep)]

    def pose_status(self, frame, palm):
        # Normalize the hand so the middle finger points up in the model crop.
        axis = palm[2] - palm[0]
        length = np.linalg.norm(axis)
        if length < 10 or axis[1] > -0.3 * length:
            return 'not_offered'
        x, y = axis / length
        rotation = np.array([[-y, x], [-x, -y]])
        coords = palm @ rotation.T
        size = np.ptp(coords, axis=0)
        center = coords.min(axis=0) + size * [0.5, 0.1]
        scale = 224 / (3 * max(size))
        matrix = np.column_stack((rotation * scale, 112 - center * scale))
        crop = cv2.warpAffine(frame, matrix, (224, 224))
        self.pose.setInput(crop[None, :, :, ::-1].astype(np.float32) / 255.0)
        points, confidence, handedness, _ = self.pose.forward(self.pose.getUnconnectedOutLayersNames())
        if not confidence.item() >= 0.8:
            return 'uncertain'
        return palm_side(points.reshape(21, 3)[:, :2], handedness.item())


def palm_side(points, handedness):
    if not open_hand(points):
        return 'not_offered'
    # Winding of wrist, index and little finger reverses when a hand turns over.
    # A 180° camera rotation preserves it. A reflection flips both handedness and winding.
    index, little = points[[5, 17]] - points[0]
    area = index[0] * little[1] - index[1] * little[0]
    if not (0 <= handedness <= 0.25 or 0.75 <= handedness <= 1):
        return 'uncertain'
    if abs(area) < 0.35 * np.linalg.norm(index) * np.linalg.norm(little):
        return 'uncertain'
    return 'ok' if (area < 0) == (handedness > 0.5) else 'back_of_hand'


def open_hand(points):
    # Four extended fingers and a visible palm, excluding fists and edge-on views.
    if not np.isfinite(points).all():
        return False
    palm = np.linalg.norm(points[9] - points[0])
    if palm < 15 or np.linalg.norm(points[5] - points[17]) < 0.5 * palm:
        return False
    for start in (5, 9, 13, 17):
        finger = points[start : start + 4]
        if finger[0, 1] - finger[-1, 1] < 0.45 * palm:
            return False
        arc = np.linalg.norm(np.diff(finger, axis=0), axis=1).sum()
        if np.linalg.norm(finger[-1] - finger[0]) < 0.90 * arc:
            return False
    return True


def measure_palm(box, depth, k, flipped):
    """Return status and optional XYZ from depth aligned to the displayed frame."""
    h, w = depth.shape
    x, y, bw, bh = box
    if not (x >= 0 and y >= 0 and x + bw <= w and y + bh <= h):
        return 'clipped', None
    if not min(bw, bh) >= 20:
        return 'too_small', None
    u, v = x + bw / 2, y + bh / 2
    radius = round(min(bw, bh) * 0.16)
    patch = depth[round(v) - radius : round(v) + radius + 1, round(u) - radius : round(u) + radius + 1]
    samples = patch[np.isfinite(patch) & (patch > 0)]
    if not samples.size or samples.size < 0.65 * patch.size:
        return 'no_depth', None
    z = float(np.median(samples))
    if np.percentile(np.abs(samples - z), 85) > 0.035:
        return 'unstable_depth', None
    if not (0.03 <= bw * z / k[0] <= 0.21):
        return 'invalid_size', None
    if flipped:
        u, v = w - 1 - u, h - 1 - v
    return 'ok', (float((u - k[2]) * z / k[0]), float((v - k[5]) * z / k[4]), z)
