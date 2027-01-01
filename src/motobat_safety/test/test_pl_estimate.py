"""pl_estimate against the SICK guide's own worked examples.  python -m pytest src/motobat_safety/test"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import pl_estimate as P  # noqa: E402


def test_mttfd_from_b10d_matches_the_guide():
    """p. 3-87: B10d 2.6e6, C 1/h, 220 d, 16 h -> 7,386 years (capped at 100 for use)."""
    assert round(2.6e6 / (0.1 * 220 * 16 * 1)) == 7386
    assert P.mttfd_from_b10d(2.6e6, 220, 16, 1) == 100.0
    assert P.mttfd_range(46) == 'high' and P.mttfd_range(12) == 'medium' and P.mttfd_range(5) == 'low'


def test_simplified_method_matches_the_guide_examples():
    """p. 3-82: three PL e -> e; a fourth PL e -> d; one d and two c -> c."""
    assert P.simplified(['e', 'e', 'e']) == 'e'
    assert P.simplified(['e', 'e', 'e', 'e']) == 'd'
    assert P.simplified(['d', 'c', 'c']) == 'c'


def test_s1b_has_no_part_below_pl_e_but_too_many_for_the_simplified_method():
    r = next(P.assess(f) for f in P.functions() if f['name'].startswith('SF3'))
    assert all(s['pl'] == 'e' for s in r['chain'])
    loaded_outside, through_the_door = r['risk']
    assert r['simplified'] == 'd' and loaded_outside['PLr'] == 'd' and loaded_outside['meets_simplified'] and loaded_outside['meets_detailed']
    assert through_the_door['PLr'] == 'e' and not through_the_door['meets_simplified']
    # with the guide's contactor pair (2.47e-8) the press switches may take the rest of PL e
    assert 4e-8 < r['budget_for_unknown']['e'] - 2.47e-8 < 5e-8


def test_s4b_contactors_would_wear_out_so_the_enable_has_no_contacts():
    per_h = 3600 / P.CYCLE_S
    assert P.mttfd_range(P.mttfd_from_b10d(P.CONTACTOR_B10D, P.D_OP, P.H_OP, per_h)) == 'high'                # once a module: fine (S1b)
    assert P.mttfd_range(P.mttfd_from_b10d(P.CONTACTOR_B10D, P.D_OP, P.H_OP, 24 * per_h)) == 'not acceptable'  # at every weld: not
    by = {f['name'].split(':')[0]: f for f in P.functions()}
    assert not any('contactor' in s['name'] for s in by['SF2']['chain'])
    for name in ('SF2', 'SF2c'):
        r = P.assess(by[name])
        assert r['risk'][0]['PLr'] == 'd' and r['risk'][0]['meets_simplified']


def test_pfhd_bands_and_risk_graph():
    assert P.pl_of_pfhd(2.47e-8) == 'e'          # the guide's Cat. 4 contactor subsystem, PL e
    assert P.pl_of_pfhd(8.0e-8 + 1.07e-9) == 'e'
    assert P.pl_of_pfhd(5e-7) == 'd'
    assert P.pl_of_pfhd(1.08e-6) == 'c'
    assert P.RISK_GRAPH[('S2', 'F2', 'P2')] == 'e' and P.RISK_GRAPH[('S2', 'F1', 'P2')] == 'd'
    assert P.RISK_GRAPH[('S1', 'F1', 'P1')] == 'a'
