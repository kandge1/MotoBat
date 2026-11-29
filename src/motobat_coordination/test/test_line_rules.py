"""line_rules.decide on hand-made reports.  python -m pytest src/motobat_coordination/test"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import line_rules as R  # noqa: E402


def test_incomplete_is_held_whatever_the_stage():
    for stage in ('pre_busbar', 'pre_weld', 'post_weld'):
        assert R.decide({'result': 'INCOMPLETE'}, stage)[0] == R.HOLD


def test_nok_is_reworked_before_the_weld_and_rejected_after():
    rep = {'result': 'NOK', 'findings': [{'cls': 'busbar_liftoff'}, {'cls': 'busbar_liftoff'}]}
    action, why = R.decide(rep, 'pre_weld')
    assert action == R.REWORK and len(why) == 1 and 're-seat the carrier' in why[0]
    assert R.decide(rep, 'post_weld')[0] == R.REJECT


def test_a_class_without_a_rule_is_flagged_for_review():
    action, why = R.decide({'result': 'NOK', 'findings': [{'cls': 'fod'}]}, 'pre_busbar')
    assert action == R.REWORK and 'no rule' in why[0]


def test_guard_bands_act_only_at_their_own_stage():
    m = {'adjacent_dh': [{'pins': [3, 4], 'dh': 0.095}], 'gaps': {'b0_c1': {'gap': 0.12}}}
    rep = {'result': 'OK', 'measurements': m}
    wide = dict(height=0.01, gap=0.05)
    assert R.decide(rep, 'pre_busbar', guard=wide)[0] == R.REWORK      # 0.095 > 0.10 - 0.01
    assert R.decide(rep, 'pre_weld', guard=wide)[0] == R.REWORK        # 0.12 > 0.15 - 0.05
    assert R.decide(rep, 'post_weld', guard=wide)[0] == R.PASS
    assert R.decide(rep, 'pre_busbar')[0] == R.PASS                    # default bands: inside
