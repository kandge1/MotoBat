"""The stack press against cases worked by hand."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import stack_press as S  # noqa: E402

T = np.full(12, S.CELL_T)


def test_perfect_cells_land_on_nominal():
    for stop in ('length', 'force'):
        x, f, length = S.press(T, stop)
        assert np.allclose(x, 0) and np.isclose(f, 3000) and np.isclose(length, 0)


def test_one_thick_cell_by_hand():
    t = T.copy()
    t[0] += 0.11                                     # cell 1 is 0.11 mm too thick
    x, f, length = S.press(t, 'force')
    assert np.isclose(x[0], 0.055) and np.allclose(x[1:], 0.11) and np.isclose(length, 0.11)
    x, f, length = S.press(t, 'length')              # 0.01 mm off each of the 11 pads; 60 N more
    assert np.isclose(x[0], 0.055) and np.isclose(x[1], 0.10) and np.isclose(x[11], 0.0) and np.isclose(length, 0)
    assert np.isclose(f, 3060)


def test_pads_and_cells_fill_the_length():
    """Add the parts up: with a length stop the last cell's far face is exactly on plate B."""
    t = T + np.random.default_rng(0).normal(0, 0.17, 12)
    x, f, _ = S.press(t)
    faces = S.NOMINAL + x
    gaps = np.diff(faces) - (t[:-1] + t[1:]) / 2
    assert np.allclose(gaps, gaps[0])                                # same force, same thickness in every pad
    assert np.isclose((S.PAD_FREE - gaps[0]) * S.K_PAD, f)
    assert np.isclose(faces[-1] + t[-1] / 2, 12 * S.CELL_T / 2 + 11 * S.PAD_T / 2)


def test_yaw_is_squeezed_out():
    assert abs(S.yaw_left(0.10)) < 0.002 and S.yaw_left(0.0) == 0


def test_side_plates_hold_the_stack_by_hand():
    """3000 N over two 101 x 1.5 mm plates is 9.9 N/mm^2; over 355 mm of aluminium that stretches 0.051 mm."""
    back, pull = S.side_plates()
    assert np.isclose(pull, 9.90, atol=0.01) and np.isclose(back, 0.0509, atol=0.0001)


def test_ordering_helps_and_keeps_every_cell():
    t = T + np.random.default_rng(1).normal(0, 0.17, 12)
    o = S.best_order(t)
    assert sorted(o) == list(range(12))
    assert np.abs(S.press(t[o])[0]).max() < np.abs(S.press(t)[0]).max()
