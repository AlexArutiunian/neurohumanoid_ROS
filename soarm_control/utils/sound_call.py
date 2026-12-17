"""Local commands paired with the stereo measurements from the same words."""

import json
import math
from collections import deque
from statistics import median

import numpy as np

from .sound_direction import BLOCK, RATE

COMMANDS = {'абу я здесь': 'here', 'абу отвернись': 'away'}


def call_angle(result, measurements, span, elapsed):
    words = result.get('result', [])
    phrase = result.get('text')
    if (
        phrase not in COMMANDS
        or [w['word'] for w in words] != phrase.split()
        or words[0]['conf'] < 0.85
        or min(w['conf'] for w in words) < 0.65
    ):
        return None
    start, end = words[0]['start'], words[-1]['end']
    if not (0.35 <= end - start <= 2.8 and 0 <= elapsed - end <= 1.6):
        return None
    # Ignore silence after the phrase and contradictory directions during it.
    values = [lag for t, lag in measurements if start <= t <= end and lag is not None]
    if len(values) < 3:
        return None
    lag = median(values)
    if sum(abs(v - lag) <= 1.5 for v in values) < 0.7 * len(values):
        return None
    return math.degrees(math.asin(max(-1.0, min(1.0, lag / span))))


class CallDetector:
    def __init__(self, path):
        import vosk

        vosk.SetLogLevel(-1)
        self.model = vosk.Model(path)
        if any(self.model.vosk_model_find_word(w) < 0 for phrase in COMMANDS for w in phrase.split()):
            raise ValueError(f'Vosk model must support {list(COMMANDS)}')
        self.reset()

    def reset(self):
        import vosk

        grammar = [*COMMANDS, 'абу не отвернись', 'абу вернись', 'привет абу', 'а вы здесь', 'абу я тут', '[unk]']
        self.rec = vosk.KaldiRecognizer(self.model, RATE, json.dumps(grammar, ensure_ascii=False))
        self.rec.SetWords(True)
        self.blocks = 0
        self.history = deque(maxlen=50)

    def feed(self, pcm, lag, span):
        self.blocks += 1
        elapsed = self.blocks * BLOCK / RATE
        self.history.append((elapsed - BLOCK / RATE / 2, lag))
        mono = np.frombuffer(pcm, '<i2').reshape(-1, 2).mean(axis=1).astype('<i2')
        if self.rec.AcceptWaveform(mono.tobytes()):
            result = json.loads(self.rec.Result())
            angle = call_angle(result, self.history, span, elapsed)
            if angle is not None:
                self.reset()
                return angle, elapsed - result['result'][0]['start'], COMMANDS[result['text']]
