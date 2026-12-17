"""Check the live score against the diagnostic output and known boundaries."""
import numpy as np
import pytest

from algorithms import Matcher


@pytest.mark.parametrize("resolution", ["64", "128", "original"])
def test_live_score(resolution):
    rng = np.random.default_rng(16)
    reference = rng.integers(0, 256, (70, 90, 3), dtype=np.uint8)
    mask = np.full(reference.shape[:2], 255, np.uint8)
    mask[:, :15] = 0
    matcher = Matcher(reference, mask, resolution)
    assert matcher.score(reference, 0) == 100.0
    assert matcher.score(reference, 1e-10) == 0.0
    crop = np.flip(reference, axis=1).copy()
    for weight in (0, 0.2, 1):
        result = matcher.compare(crop, 0.1, weight)
        expected = 100.0 * int(result["changed"].sum()) / int(matcher.valid.sum())
        assert matcher.score(crop, 0.1, weight) == result["score"] == expected
    empty = Matcher(reference, np.zeros_like(mask), resolution)
    assert empty.score(crop, 0) is None
