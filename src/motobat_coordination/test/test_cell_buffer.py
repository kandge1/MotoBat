"""The turning cell buffer against cases worked by hand."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import cell_buffer as B  # noqa: E402


def buffer(**kw):
    return B.CellBuffer(np.random.default_rng(3), 0.5 / 3, **kw)


def test_turn_times_by_hand():
    """90 deg = 1.571 rad at 12 rad/s^2: speed up for half, slow down for half, 2 sqrt(1.571 / 12) = 0.72 s."""
    assert B.turn_s(90) == pytest.approx(0.724, abs=0.001) and B.turn_s(-90) == B.turn_s(90) and B.turn_s(0) == 0
    a = B.V_MAX ** 2 / B.ACC                            # where the top speed is just reached: both formulas agree
    assert B.turn_s(np.degrees(a) * 0.9999) == pytest.approx(B.turn_s(np.degrees(a) * 1.0001), abs=1e-3)


def test_every_cell_once_and_the_right_pocket_at_the_pick_point():
    b = buffer()
    before = [c[0] for c in b.cells]
    b.start_module()
    assert sorted(b.order) == list(range(12))
    for k in range(12):
        p = int(b.order[k])
        assert B.shortest(p * B.STEP + b.angle) == pytest.approx(0, abs=1e-9)      # pocket p is at the pick point
        assert b.module[k] == before[p] and b.cells[p][0] == before[p]             # and still holds this module's cell
        steps, s = b.swap(k)
        assert s == pytest.approx(sum(v for _, v in steps)) and all(abs(d) <= 180 for d, _ in steps if d != 'load')
    assert not set(before) & {c[0] for c in b.cells}                               # twelve new cells for the next one


def test_ordering_keeps_cells_in_tolerance_despite_the_gauge():
    b, worst = buffer(), []
    for _ in range(60):
        b.start_module()
        worst.append(b.worst_x())
        for k in range(12):
            b.swap(k)
    ordered, arrival = np.array(worst).T
    assert (ordered > 0.20).mean() <= 0.05 and (arrival > 0.20).mean() > 0.6


def test_arrival_order_is_the_control():
    b = buffer(ordered=False)
    b.start_module()
    o, a = b.worst_x()
    assert o == a
