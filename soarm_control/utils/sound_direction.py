"""Estimate horizontal delay from simultaneous stereo samples. No voice identification."""

from collections import deque

import numpy as np

RATE = 48000
BLOCK = 4800  # 100 ms
WINDOW = np.hanning(1600)
FREQ = np.fft.rfftfreq(3200, 1 / RATE)
BAND = (FREQ >= 300) & (FREQ <= 6000)


def estimate(pcm, max_lag=14, reverse=False, min_db=-48):
    """GCC with smoothed spectral normalization. Positive delay means sound from the right."""
    x = np.frombuffer(pcm, '<i2').reshape(BLOCK, 2).astype(float)
    x -= x.mean(axis=0)
    level = 10 * np.log10(1e-12 + np.mean(x**2, axis=0) / 32768**2)
    result = dict(state='quiet', db=round(float(level.max()), 1), lag=None, quality=0.0, span=max_lag)
    if level.max() < min_db:
        return result
    if level.min() < min_db - 12 or np.array_equal(x[:, 0], x[:, 1]):
        return dict(result, state='mono')
    # Average overlapping windows before normalizing so incoherent bins get less weight.
    frames = np.lib.stride_tricks.sliding_window_view(x, len(WINDOW), axis=0)[::800]
    left, right = np.fft.rfft(frames * WINDOW, n=3200, axis=-1).transpose(1, 0, 2)
    cross = (left * right.conj()).sum(axis=0)
    scale = np.sqrt((abs(left) ** 2).sum(axis=0) * (abs(right) ** 2).sum(axis=0))
    spectrum = np.zeros_like(cross)
    spectrum[BAND] = cross[BAND] / (scale[BAND] + scale[BAND].mean() * 0.015 + 1e-9)
    corr = np.fft.irfft(spectrum) * (len(FREQ) - 1) / BAND.sum()
    lags = np.arange(-max_lag - 1, max_lag + 2)
    curve = corr[lags]
    i = int(curve.argmax())
    peak = curve[i]
    result.update(state='uncertain', quality=round(float(peak), 2))
    if abs(lags[i]) > max_lag or peak < 0.2 or peak < 1.3 * curve[abs(lags - lags[i]) >= 5].max():
        return result
    a, b = curve[i - 1], curve[i + 1]
    lag = lags[i] + (b - a) / max(2 * (2 * peak - a - b), 1e-9)
    lag = round(float(lag) * (-1 if reverse else 1), 2)
    return dict(result, state=side(lag), lag=lag)


def side(lag):
    return 'center' if abs(lag) < 1.5 else 'right' if lag > 0 else 'left'


class DirectionFilter:
    """Require agreement in two of the last three blocks. Never hold a missing input."""

    def __init__(self):
        self.recent = deque(maxlen=3)

    def update(self, result):
        if result['state'] in ('offline', 'mono', 'quiet'):
            self.recent.clear()
            return result
        self.recent.append(result)
        valid = [item for item in self.recent if item['lag'] is not None]
        if len(valid) >= 2:
            a, b = valid[-2:]
            if abs(a['lag'] - b['lag']) <= 3:
                lag = round((a['lag'] + b['lag']) / 2, 2)
                return dict(b, state=side(lag), lag=lag, db=result['db'])
        return dict(result, state='uncertain', lag=None)
