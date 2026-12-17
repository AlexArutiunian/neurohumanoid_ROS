"""Private reference data and camera hardware are unnecessary for these tests."""

from unittest.mock import Mock

import numpy as np
import pytest

from soarm_control.utils.face_identity import FaceGallery, embedding, match


@pytest.mark.parametrize(
    'scores,expected',
    [
        ([0.72, 0.18], 'A'),
        ([0.21, 0.67], 'B'),
        ([0.39, 0.08], None),
        ([0.61, 0.59], None),
    ],
)
def test_label_needs_confident_and_distinct_match(scores, expected):
    assert match(['A', 'B'], np.array(scores)) == expected


def test_normalized_features_and_unknown_for_tiny_faces():
    model = Mock()
    model.feature.return_value = np.ones((1, 128), np.float32)
    assert np.linalg.norm(embedding(model, None, None)) == pytest.approx(1)
    model.feature.return_value.fill(0)
    with pytest.raises(ValueError):
        embedding(model, None, None)
    gallery = FaceGallery.__new__(FaceGallery)
    assert gallery.identify(None, [0, 0, 40, 52]) is None


def test_second_reference_is_not_a_competing_person():
    assert match(['A', 'B', 'B'], np.array([0.1, 0.6, 0.62])) == 'B'
    assert match(['A', 'B', 'B'], np.array([0.59, 0.6, 0.62])) is None
