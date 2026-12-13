import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from soarm_control.utils.wrist_orientation import (
    JOINTS, BinaryFlip, rotation, vertical_score, wrist_rotation,
)


def test_mount_axes_follow_physical_inversion():
    # Optical X, image-up Z: rotation around optical axis must reverse image-up.
    axis, up = [1, 0, 0], [0, 0, 1]
    normal, projection = vertical_score(np.eye(3), axis, up)
    inverted, _ = vertical_score(rotation(0, math.pi), axis, up)
    assert normal == pytest.approx(1)
    assert inverted == pytest.approx(-1)
    assert projection == pytest.approx(1)
    # Tilting from above/below can invert the image even with no wrist-roll change.
    assert vertical_score(rotation(1, math.pi), axis, up)[0] == pytest.approx(-1)


def test_vertical_view_holds_last_state():
    score, projection = vertical_score(rotation(1, math.pi/2), [1, 0, 0], [0, 0, 1])
    state = BinaryFlip(initial=True)
    assert state.update(score, projection, 0)
    assert state.update(score, projection, 10)


def test_flip_requires_stable_candidate_and_hysteresis():
    state = BinaryFlip()
    assert not state.update(-1, 1, 0)
    assert not state.update(-1, 1, .2)
    assert state.update(-1, 1, .5)
    for now, score in [(1, -.1), (2, .1), (3, -.24), (4, .24)]:
        assert state.update(score, 1, now)
    assert state.update(1, 1, 5)
    assert not state.update(1, 1, 5.5)


def test_invalid_or_ambiguous_input_cancels_pending_flip():
    state = BinaryFlip()
    state.update(-1, 1, 0)
    assert not state.update(float('nan'), 1, .3)
    assert not state.update(-1, 1, .6)
    assert not state.update(-1, 1, .8)
    assert state.update(-1, 1, 1.1)


def test_kinematic_zero_and_per_joint_offsets():
    origins = {name: [0, 0, 0] for name in JOINTS}
    raw = {name: 2048 for name in JOINTS}
    np.testing.assert_allclose(wrist_rotation(raw, origins), np.eye(3))
    raw['wrist_roll'] += 1024
    np.testing.assert_allclose(wrist_rotation(raw, origins), rotation(2, math.pi/2))
    np.testing.assert_allclose(wrist_rotation(raw, origins, encoder_zero=raw), np.eye(3))


@pytest.mark.parametrize('axis,up', [([0, 0, 0], [0, 1, 0]),
                                    ([1, 0, 0], [1, 0, 0]),
                                    ([1, 0, 0], [0, float('nan'), 0])])
def test_invalid_mount_is_rejected(axis, up):
    with pytest.raises(ValueError):
        vertical_score(np.eye(3), axis, up)
