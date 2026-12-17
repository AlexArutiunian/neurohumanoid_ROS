"""Optional local SFace labels. Identity never selects the tracking target."""

import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
import numpy as np

MODEL = 'face_recognition_sface_2021dec.onnx'


def embedding(model, frame, face):
    feature = model.feature(model.alignCrop(frame, face)).flatten()
    norm = np.linalg.norm(feature)
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError('Invalid SFace embedding')
    return feature / norm


def match(names, scores):
    best = int(scores.argmax())
    # Multiple portraits of the same person are not competing identities.
    rival = max((s for name, s in zip(names, scores, strict=True) if name != names[best]), default=-1)
    if scores[best] < 0.40 or scores[best] - rival < 0.06:
        return None
    return names[best]


class FaceGallery:
    def __init__(self, directory):
        from PIL import ImageFont

        folder = Path(directory).expanduser()
        with np.load(folder / 'gallery.npz', allow_pickle=False) as data:
            self.names = data['names'].tolist()
            self.refs = data['vectors'].astype(np.float32)
        if (
            not self.names
            or self.refs.shape != (len(self.names), 128)
            or not np.allclose(np.linalg.norm(self.refs, axis=1), 1, atol=1e-4)
        ):
            raise ValueError('Expected normalized SFace references')
        self.model = cv2.FaceRecognizerSF.create(str(folder / MODEL), '')
        self.font = ImageFont.truetype('DejaVuSans.ttf', 18)

    def identify(self, frame, face):
        if min(face[2:4]) < 48:
            return None
        return match(self.names, self.refs @ embedding(self.model, frame, face))

    def annotate(self, frame, details):
        from PIL import Image, ImageDraw

        # White on black is channel-order independent on the BGR preview.
        image = Image.fromarray(frame)
        draw = ImageDraw.Draw(image)
        for item in details:
            x, y = item['bbox'][:2]
            text = item['identity'] or 'Неизвестный'
            width = int(self.font.getlength(text)) + 12
            x = max(0, min(x, image.width - width))
            y = max(30, min(y - 28 if y >= 58 else y + 3, image.height - 26))
            draw.rectangle((x, y, x + width, y + 24), fill='black')
            draw.text((x + 6, y), text, font=self.font, fill='white')
        frame[:] = np.asarray(image)


def enroll():
    parser = argparse.ArgumentParser(description='Build local SFace references from labeled portraits')
    parser.add_argument('models', type=Path)
    parser.add_argument('portraits', nargs='+', metavar='NAME=PATH')
    args = parser.parse_args()
    detector = cv2.FaceDetectorYN.create(
        str(args.models / 'face_detection_yunet_2023mar.onnx'), '', (640, 480), 0.8
    )
    model = cv2.FaceRecognizerSF.create(str(args.models / MODEL), '')
    names, refs = [], []
    for portrait in args.portraits:
        name, _, path = portrait.partition('=')
        frame = cv2.imread(path)
        if not name.strip() or frame is None:
            parser.error('Each entry needs a name and a readable image')
        scale = min(1.0, 640 / max(frame.shape[:2]))
        frame = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        detector.setInputSize(frame.shape[1::-1])
        _, faces = detector.detect(frame)
        if faces is None or len(faces) != 1 or min(faces[0, 2:4]) < 48:
            parser.error(f'{name}: expected one clear face')
        names.append(name.strip())
        refs.append(embedding(model, frame, faces[0]))
    with NamedTemporaryFile(dir=args.models, delete=False) as tmp:
        np.savez(tmp, names=names, vectors=np.stack(refs))
    Path(tmp.name).replace(args.models / 'gallery.npz')


if __name__ == '__main__':
    enroll()
