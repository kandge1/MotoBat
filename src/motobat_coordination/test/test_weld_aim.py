"""The weld aim against cases worked by hand, and on a real inspection report."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1] / 'scripts'))
import weld_aim as A  # noqa: E402

REPORTS = HERE.parents[2] / 'motobat_interfaces/test/reports'


def test_taught_points_match_the_drawing():
    """24 welds on y = +-57.5; 2.5 mm inboard at a busbar's end, where it covers 13.5 of the pad's 18.5 mm."""
    t = A.aim()
    assert len(t) == 24 and {abs(y) for _, y in t.values()} == {57.5}
    assert t[(0, 1)][0] == pytest.approx(-154 + 2.5) and t[(2, 1)][0] == pytest.approx(-98 - 2.5) and t[(1, 1)][0] == pytest.approx(-126)


def test_a_shifted_busbar_by_hand():
    """Busbar 3 is 0.4 mm along the line and 0.3 mm across: every weld follows across; along the line only the
    overlap's middle moves, half as far at the ends and not at all in the middle."""
    t, a = A.aim(), A.aim({3: (0.4, 0.3, 0.0)})
    move = {k: np.subtract(a[(k, 1)], t[(k, 1)]) for k in range(3)}
    assert np.allclose([m[1] for m in move.values()], 0.3)
    assert move[0][0] == pytest.approx(0.2) and move[1][0] == pytest.approx(0.0) and move[2][0] == pytest.approx(0.2)
    assert all(np.allclose(a[j], t[j]) for j in t if j not in {(0, 1), (1, 1), (2, 1)})             # the others stay


def test_rotation_and_module_pose():
    """0.1 deg over 70 mm is 0.122 mm, opposite at the two ends; the module's own shift moves every weld."""
    t, a = A.aim(), A.aim({1: (0, 0, 0.1)})
    assert a[(8, 1)][1] - t[(8, 1)][1] == pytest.approx(math.radians(0.1) * 67.5)
    assert a[(3, 1)][1] - t[(3, 1)][1] == pytest.approx(-math.radians(0.1) * 67.5)
    b = A.aim(module=(0.1, -0.2, 0.0))
    assert all(np.allclose(np.subtract(b[j], t[j]), (0.1, -0.2)) for j in t)


def test_no_weld_without_a_full_measurement():
    full = {i: (0, 0, 0) for i in A.BARS}
    assert A.usable(full, (0, 0, 0)) is None
    assert A.usable({i: v for i, v in full.items() if i != 2}, (0, 0, 0)) and A.usable(full, None)


@pytest.mark.parametrize('name', ['clean_pre_weld_m0', 'grr_busbar_liftoff_busbar_gap_p9_l0_t0'])
def test_a_real_report_can_be_aimed_with(name):
    """Both reports are of modules whose busbars are in place: the aim must stay at the taught points."""
    bars, module = A.from_report(json.loads((REPORTS / f'{name}.report.json').read_text()))
    assert A.usable(bars, module) is None
    along, across = A.worst_miss(A.aim(bars), A.aim())
    assert along < 0.01 and across < 0.03 and max(map(abs, module)) < 0.5


def test_aiming_beats_the_taught_points_in_the_simulation():
    worst = np.array([[A.score(s, A.aim())[1], A.score(s, A.aim(s['s3b_bars'], s['s3b_module']))[1]]
                      for s in (A.simulated(f'm{i}') for i in range(400))])
    assert (worst[:, 1] > 0.25).mean() < 0.01 < 0.2 < (worst[:, 0] > 0.25).mean()
    assert A.simulated('module_1') == A.simulated('module_1')         # every station sees the same module
