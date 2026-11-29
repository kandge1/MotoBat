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


def test_pfhd_bands_and_risk_graph():
    assert P.pl_of_pfhd(2.47e-8) == 'e'          # the guide's Cat. 4 contactor subsystem, PL e
    assert P.pl_of_pfhd(8.0e-8 + 1.07e-9) == 'e'
    assert P.pl_of_pfhd(5e-7) == 'd'
    assert P.pl_of_pfhd(1.08e-6) == 'c'
    assert P.RISK_GRAPH[('S2', 'F2', 'P2')] == 'e' and P.RISK_GRAPH[('S2', 'F1', 'P2')] == 'd'
    assert P.RISK_GRAPH[('S1', 'F1', 'P1')] == 'a'
