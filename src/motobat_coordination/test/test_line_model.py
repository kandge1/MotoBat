"""line_model against hand-worked cases.  python -m pytest src/motobat_coordination/test"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import line_model as M  # noqa: E402

V, SETTLE, WAIT, CLEAR = M.SPEED, M.SETTLE_S, M.WAIT_M, M.CLEAR_M
SEG_IN = WAIT / V + SETTLE                       # wait position -> its stop
CLEAR_S = CLEAR / V


def test_one_pallet_one_station():
    line, ev = M.replay([('a', 0.0)], [], {'a': 10.0}, 1)
    (p,) = line.done
    assert [e[:2] for e in ev] == [(pytest.approx(SEG_IN), 'job_start'), (pytest.approx(SEG_IN + 10), 'job_end')]
    assert p.left_t == pytest.approx(SEG_IN + 10 + 1.0 / V + SETTLE)        # stop -> out is 1.0 m


def test_exit_gap_is_job_plus_exchange():
    """A pallet queued at WAIT moves in once the leaving one has cleared: J + clear + wait->stop."""
    line, ev = M.replay([('a', 0.0)], [], {'a': 10.0}, 4)
    s = M.summary(line, ev, warmup=1)
    assert s['cycle_s'] == pytest.approx(10.0 + CLEAR_S + SEG_IN)


def test_gate_scan_speed_is_in_the_segment():
    line = M.Line([('a', 0.0), ('b', 2.0)], gates=[1.0])
    d = 2.0 - WAIT                                    # stop a -> wait b
    assert line.seg_time(1, 2) == pytest.approx((d - M.SCAN_M) / V + M.SCAN_M / M.SCAN_SPEED + SETTLE)
    assert line.seg_time(2, 3) == pytest.approx(SEG_IN)                       # no gate after the wait


def test_the_slowest_station_sets_the_cycle_and_blocks_upstream():
    line, ev = M.replay([('a', 0.0), ('b', 2.0)], [], {'a': 5.0, 'b': 20.0}, 6)
    s = M.summary(line, ev, warmup=2)
    assert s['cycle_s'] == pytest.approx(20.0 + CLEAR_S + SEG_IN)
    assert s['utilisation']['b'] == pytest.approx(20.0 / s['cycle_s'])
    assert s['utilisation']['a'] < 0.3


def test_every_pallet_gets_every_job_once_and_in_order():
    stops = [('a', 0.0), ('b', 1.5), ('c', 3.0)]
    line, ev = M.replay(stops, [0.8], {'a': 3.0, 'b': 7.0, 'c': 4.0}, 5)
    assert len(line.done) == 5
    for pid in range(5):
        seq = [st for _, k, st, q in ev if k == 'job_start' and q == pid]
        assert seq == ['a', 'b', 'c']
    exits = [p.left_t for p in sorted(line.done, key=lambda p: p.pid)]
    assert exits == sorted(exits)                     # no overtaking


def test_a_stop_without_a_queue_place():
    """b has no wait position: the pallet goes from stop a straight to stop b, and a pallet can't leave a
    while b is busy, so it blocks a instead of standing in b's doorway."""
    line, ev = M.replay([('a', 0.0), ('b', 1.5)], [], {'a': 5.0, 'b': 20.0}, 4, no_wait=('b',))
    assert [p[:2] for p in line.positions] == [('wait', 'a'), ('stop', 'a'), ('stop', 'b'), ('out', None)]
    t = {(k, st, p): v for v, k, st, p in ev}
    assert t['job_start', 'b', 0] == pytest.approx(t['job_end', 'a', 0] + 1.5 / V + SETTLE)
    assert t['job_start', 'b', 1] == pytest.approx(t['job_end', 'b', 0] + CLEAR_S + 1.5 / V + SETTLE)
    assert t['job_end', 'a', 1] < t['job_end', 'b', 0]                     # a was done, and had to hold its pallet
