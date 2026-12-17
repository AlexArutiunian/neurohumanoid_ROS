import numpy as np
import pytest

from soarm_control.utils.sound_direction import BLOCK, DirectionFilter, estimate


def stereo(lag):
    rng = np.random.default_rng(2026)
    sound = rng.normal(0, 3000, BLOCK)
    return np.column_stack((np.roll(sound, lag) * 0.7, sound + rng.normal(0, 250, BLOCK))).astype('<i2')


@pytest.mark.parametrize('lag,side', [(-8, 'left'), (-3, 'left'), (0, 'center'), (5, 'right'), (11, 'right')])
def test_direction(lag, side):
    data = stereo(lag)
    result = estimate(data)
    assert result['state'] == side
    assert result['lag'] == pytest.approx(lag, abs=0.2)
    assert estimate(data, reverse=True)['lag'] == -result['lag']


def test_ignore_silence_dual_mono_and_unrelated_channels():
    assert estimate(bytes(BLOCK * 4))['state'] == 'quiet'
    data = stereo(1)
    data[:, 0] = data[:, 1]
    assert estimate(data)['state'] == 'mono'
    for samples in (
        data,
        stereo(40),
        stereo(3) // 100,
        np.random.default_rng(42).integers(-5000, 5000, (BLOCK, 2), dtype=np.int16),
    ):
        assert estimate(samples)['lag'] is None


def test_no_single_spike_or_stale_direction():
    history = DirectionFilter()
    left, right = estimate(stereo(-4)), estimate(stereo(6))
    assert history.update(left)['lag'] is None
    assert history.update(right)['lag'] is None
    assert history.update(right)['state'] == 'right'
    assert history.update(left)['lag'] is None
    assert history.update(left)['state'] == 'left'
    assert history.update(estimate(bytes(BLOCK * 4)))['lag'] is None
    assert history.update(left)['lag'] is None
    assert history.update({'state': 'offline'}) == {'state': 'offline'}
    assert history.update(left)['lag'] is None


def test_call_uses_only_stable_direction_during_exact_words():
    from soarm_control.utils.sound_call import call_angle

    result = dict(
        text='абу я здесь',
        result=[
            dict(word='абу', conf=0.99, start=1.1, end=1.4),
            dict(word='я', conf=0.89, start=1.5, end=1.6),
            dict(word='здесь', conf=0.92, start=1.6, end=2.1),
        ],
    )
    history = [(0.7, -3), (1.2, 2.4), (1.6, 2.5), (1.8, 2.6), (2.3, -4), (2.4, -5)]
    assert call_angle(result, history, 5, 3) == pytest.approx(30)
    assert call_angle(result, history, 5, 5) is None
    assert call_angle(result, history[:3], 5, 3) is None
    assert call_angle(result, [(1.2, -4), (1.4, -3), (1.6, 4), (1.8, 3)], 5, 3) is None
    for other in ['я здесь', 'абу', 'абу я здесь нет', 'привет абу', '[unk] абу я здесь']:
        assert call_angle(dict(result, text=other), history, 5, 3) is None
    result['result'][0]['conf'] = 0.4
    assert call_angle(result, history, 5, 3) is None


def test_away_requires_exact_phrase():
    from soarm_control.utils.sound_call import call_angle

    result = dict(
        text='абу отвернись',
        result=[
            dict(word='абу', conf=0.98, start=0.1, end=0.4),
            dict(word='отвернись', conf=0.95, start=0.45, end=1.1),
        ],
    )
    history = [(0.3, -2.5), (0.6, -2.5), (0.9, -2.5)]
    assert call_angle(result, history, 5, 1.6) == pytest.approx(-30)
    for phrase in ('отвернись', 'абу вернись', 'абу я здесь', 'абу не отвернись'):
        assert call_angle(dict(result, text=phrase), history, 5, 1.6) is None
