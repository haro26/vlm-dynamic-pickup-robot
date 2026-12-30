import numpy as np
from vdp_perception.depth import box_depth

BOX = (20, 20, 80, 80)


def img(v=5.0):
    return np.full((100, 100), v, np.float32)


def test_plain_median_with_noise():
    d = img(2.0) + np.random.default_rng(0).normal(0, 0.03, (100, 100)).astype(np.float32)
    assert abs(box_depth(d, BOX) - 2.0) < 0.01


def test_nan_inf_and_out_of_range_ignored():
    d = img(1.5)
    d[40:50, :] = np.nan
    d[50:53, :] = np.inf
    d[53:55, :] = 0.05
    d[55:56, :] = 50.0
    assert np.isclose(box_depth(d, BOX), 1.5)


def test_too_few_valid_returns_none():
    d = img(np.nan)
    assert box_depth(d, BOX) is None
    d[50, 50] = 1.0
    assert box_depth(d, BOX) is None


def test_background_majority_still_picks_object():
    # 중앙부의 60%가 배경(4m), 40%가 물체(1m)
    d = img(4.0)
    d[:, :48] = 1.0
    assert np.isclose(box_depth(d, BOX), 1.0)


def test_few_foreground_pixels_do_not_win():
    d = img(3.0)
    d[:, 38:40] = 0.5          # 앞쪽을 스치는 얇은 물체 (약 8%)
    assert np.isclose(box_depth(d, BOX), 3.0)


def test_box_outside_or_tiny():
    d = img(2.0)
    assert box_depth(d, (200, 200, 300, 300)) is None
    assert box_depth(d, (50, 50, 52, 52), min_pixels=8) is None
    assert box_depth(d, (-50, -50, 90, 90)) is not None
