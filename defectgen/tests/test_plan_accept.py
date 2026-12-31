"""F11's acceptance test: s1 against s0, case by case."""

from __future__ import annotations

import json

import numpy as np
import pytest

pytest.importorskip("scipy")

from defectgen.plan_accept import class_coverage, compare, mcnemar_one_sided  # noqa: E402

Q = {"stages": {"pre_busbar": {"FOD": {"members": ["fod"]}}}}
FAMS = {"fod": {"stage": "pre_busbar"}}


def _plans(d, covered):
    d.mkdir()
    np.savez(d / "pre_busbar.patches.npz", classes=np.array(["FOD"]), area=np.ones(100),
             required=np.ones((1, 100), bool), **{"fixed+arm": np.arange(100)[None, :] < covered})
    return d


def _root(d, outcomes, fa=0):
    (d / "pod").mkdir(parents=True)
    rows = [{"family": "fod", "name": f"c{i}", "cls": "fod", "truth": "must_find",
             "setups": {"fixed+arm": {"outcome": o, "false_alarms": 0}}} for i, o in enumerate(outcomes)]
    rows.append({"family": "fod", "name": "null", "cls": "fod", "truth": "dont_care",
                 "setups": {"fixed+arm": {"outcome": "not_found", "false_alarms": fa}}})
    (d / "pod" / "index.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    return d


def test_mcnemar_counts_only_the_cases_the_plans_disagree_on():
    assert mcnemar_one_sided(0, 0) == 1.0
    assert mcnemar_one_sided(5, 0) == pytest.approx(1 / 32)          # 5 of 5 against s1: p = 0.5^5
    assert mcnemar_one_sided(2, 2) > 0.5


def test_coverage_is_the_area_fraction_of_required_patches(tmp_path):
    assert class_coverage(_plans(tmp_path / "p", 97), "pre_busbar", "fod", Q) == pytest.approx(0.97)


def test_equal_plans_are_accepted_and_a_worse_one_is_not(tmp_path):
    p1, p0 = _plans(tmp_path / "p1", 99), _plans(tmp_path / "p0", 100)
    s0 = _root(tmp_path / "s0", ["hit"] * 20)
    same = compare(_root(tmp_path / "same", ["hit"] * 20), s0, p1, p0, Q, families=FAMS)
    assert same["accept_s1"]
    worse = compare(_root(tmp_path / "worse", ["miss"] * 6 + ["hit"] * 14), s0, p1, p0, Q, families=FAMS)
    assert not worse["classes"]["fod"]["recall_ok"] and not worse["accept_s1"]
    # 1 % coverage given up over 20 cases allows one extra not_covered, not five
    one = compare(_root(tmp_path / "one", ["not_covered"] + ["hit"] * 19), s0, p1, p0, Q, families=FAMS)
    assert one["classes"]["fod"]["coverage_ok"]
    five = compare(_root(tmp_path / "five", ["not_covered"] * 5 + ["hit"] * 15), s0, p1, p0, Q, families=FAMS)
    assert not five["classes"]["fod"]["coverage_ok"]
    noisy = compare(_root(tmp_path / "noisy", ["hit"] * 20, fa=1), s0, p1, p0, Q, families=FAMS)
    assert not noisy["false_alarms_ok"] and not noisy["accept_s1"]
