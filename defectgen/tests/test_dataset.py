"""The labelled dataset (task 1.7): recipes are deterministic, the out-of-spec
rule judges from the true parameters, and the GRR design is crossed.
No scans here; the pilot run exercises the whole pipeline."""

from __future__ import annotations

import json

import numpy as np
import pytest

pytest.importorskip("open3d")

from defectgen.dataset import (  # noqa: E402
    Recipe, SetupCoverage, _seam_pairs, _seed, clean_cases, fixture_error, grr_cases, judge, levels,
    load_dataset_params, pod_cases, score, tolerance,
)
from defectgen.config import load  # noqa: E402
from defectgen.detect import load_detect_params  # noqa: E402

Q, DP = load_dataset_params(), load_detect_params()


def test_seeds_are_stable_and_distinct():
    assert _seed("pod", "fod", 2, 3) == _seed("pod", "fod", 2, 3)
    cases = pod_cases(Q, DP)
    assert len({c.seed for c in cases}) == len(cases)
    assert [c.seed for c in pod_cases(Q, DP)] == [c.seed for c in cases]


def test_tolerance_levels_straddle_the_tolerance():
    fam = Q["families"]["terminal_height"]
    tol = tolerance(fam, DP)
    assert tol == DP["terminal"]["height_tol"]
    lv = levels(fam, Q, DP)
    assert sum(v <= tol for v in lv) == 2 and sum(v > tol for v in lv) == len(lv) - 2


def _r(family, magnitude, **params):
    fam = Q["families"][family]
    p = dict(params)
    if "D" in fam:
        p["D"] = fam["D"]
    return Recipe("pod", family, fam["cls"], fam["stage"], fam["kind"], magnitude, 0, "x", p,
                  tol=tolerance(fam, DP))


def test_judge_uses_the_true_parameters():
    tol = DP["cell"]["pos_tol"]
    # A diagonal shift is judged on its length, not on either component.
    assert judge(_r("cell_shift", 0.15, dx=0.15, dy=0.15)) == "must_find"
    assert judge(_r("cell_shift", 0.8 * tol, dx=0.8 * tol, dy=0.0)) == "in_spec"
    assert judge(_r("terminal_height", 0.08, dz=-0.08)) == "in_spec"
    assert judge(_r("terminal_height", 0.12, dz=-0.12)) == "must_find"
    assert judge(_r("spatter", 0.1)) == "dont_care"
    assert judge(_r("spatter", 0.15)) == "must_find"
    assert judge(_r("missing_cell", 1.0)) == "must_find"


def test_fixture_error_is_a_small_rigid_motion():
    rng = np.random.default_rng(0)
    ts = [fixture_error(rng, Q) for _ in range(500)]
    for t in ts[:20]:
        assert np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3)) and np.isclose(np.linalg.det(t[:3, :3]), 1.0)
    xy = np.array([t[:2, 3] for t in ts])
    assert np.std(xy) == pytest.approx(Q["fixture"]["sigma_xy"], rel=0.15)


def test_grr_is_crossed_parts_by_loads_by_trials():
    g = Q["tiers"]["grr"]
    cases = [c for c in grr_cases(Q, DP) if c.name.startswith("terminal_height")]
    assert len(cases) == g["parts"] * g["loads"] * g["trials"]
    # A part keeps its seed (so its defect location and true value) across loads and trials.
    by_part = {}
    for c in cases:
        by_part.setdefault(c.params["part"], set()).add((c.seed, c.params["dz"]))
    assert all(len(v) == 1 for v in by_part.values())
    dz = sorted(next(iter(v))[1] for v in by_part.values())
    tol = DP["terminal"]["height_tol"]
    assert dz[0] == pytest.approx(-g["spread"] * tol) and dz[-1] == pytest.approx(g["spread"] * tol)


def test_every_family_is_injectable_and_every_stage_has_clean_modules():
    from defectgen.dataset import injector

    cfg = load()
    assert len(clean_cases(Q)) == 3 * Q["tiers"]["clean"]["modules"]
    assert all(0 <= b < 5 and 0 <= c < cfg.n_cells for b, c in _seam_pairs(cfg))
    for fam in Q["families"]:
        if fam in ("fod", "handling_damage"):
            continue          # these need the scene to find a surface point; the pilot covers them
        r = _r(fam, levels(Q["families"][fam], Q, DP)[-1])
        assert callable(injector(r, cfg, None, np.random.default_rng(1)))
        assert r.params


def _dent(x, y, z, r=4.0):
    return {"cls": "handling_damage", "magnitude": 0.4, "location": [x, y, z],
            "bounds": [[x - r, y - 0.4, z - r], [x + r, y + 0.01, z + r]], "stage": "pre_busbar"}


def _report(*finds):
    return {"stage": "pre_busbar", "result": "NOK" if finds else "OK", "uncovered": {},
            "findings": [{"cls": "handling_damage", "magnitude": 0.4, "location": d["location"], "bounds": d["bounds"],
                          "feature": "", "capture": "fixed"} for d in finds]}


def test_a_miss_where_the_setup_does_not_look_is_not_covered():
    """POD is conditional on the location being inspected: a dent on a face
    the setup never looks at is a coverage gap, scored apart from misses."""
    r = Recipe("pod", "handling_damage", "handling_damage", "pre_busbar", "presence", 0.4, 1, "x", truth="must_find")
    a, b = _dent(0, -75.5, 50), _dent(100, -75.5, 50)
    labels = {"defects": [a, b]}
    blind = lambda d: d["location"][0] != 0  # noqa: E731   (a is out of view, b in view)
    assert score(_report(), {"defects": [a]}, r, seen=blind)["outcome"] == "not_covered"
    assert score(_report(), {"defects": [a]}, r)["outcome"] == "miss"            # no coverage map: a miss
    assert score(_report(), {"defects": [b]}, r, seen=blind)["outcome"] == "miss"
    assert score(_report(b), labels, r, seen=blind)["outcome"] == "hit"         # found all it looks at
    assert score(_report(a), labels, r, seen=blind)["outcome"] == "partial"     # missed one in view
    sc = score(_report(), labels, r, seen=blind)
    assert sc["outcome"] == "miss" and sc["not_looked_at"] == 1


def test_a_target_on_an_item_the_report_could_not_measure_is_not_covered():
    """F10k: a capture too coarse to measure a seam says so in `uncovered`; a short weld on
    that seam was not looked at, so it is `not_covered`, not a miss. A seam it did measure
    still scores a miss."""
    r = Recipe("pod", "short_weld", "short_weld", "post_weld", "tolerance", 0.3, 1, "x", truth="must_find")
    seams = [{"index": 0, "start": [-157.5, -60.0, 102.5], "end": [-145.5, -60.0, 102.5]},
             {"index": 1, "start": [-157.5, -55.0, 102.5], "end": [-145.5, -55.0, 102.5]}]
    on = lambda y: {"cls": "short_weld", "magnitude": 0.3, "location": [-151.5, y, 102.5],  # noqa: E731
                    "bounds": [[-157.5, y - 1, 102], [-145.5, y + 1, 103]], "stage": "post_weld"}
    rep = {"stage": "post_weld", "result": "INCOMPLETE", "uncovered": {"seam": [0]}, "findings": []}
    assert score(rep, {"defects": [on(-60.0)], "seams": seams}, r)["outcome"] == "not_covered"
    assert score(rep, {"defects": [on(-55.0)], "seams": seams}, r)["outcome"] == "miss"
    assert score(rep, {"defects": [on(-60.0), on(-55.0)], "seams": seams}, r)["outcome"] == "miss"
    rep["uncovered"] = {}
    assert score(rep, {"defects": [on(-60.0)], "seams": seams}, r)["outcome"] == "miss"


def test_setup_coverage_reads_the_patches_task_1_5_saved(tmp_path):
    """Two handling-damage patches: a top face both setups cover and a side
    face only the arm covers. A dent's box is looked up against them."""
    np.savez(tmp_path / "pre_busbar.patches.npz",
             centroid=np.array([[0.0, 70.0, 105.0], [0.0, 75.5, 50.0]]),
             classes=np.array(["cell_placement", "handling_damage"]),
             required=np.array([[False, False], [True, True]]),
             fixed=np.array([[False, False], [True, False]]),
             arm=np.array([[False, False], [True, True]]))
    cov = SetupCoverage(tmp_path)
    side = [[-4, 75.1, 46], [4, 75.51, 54]]
    assert cov.seen("pre_busbar", "fixed", "handling_damage", side) is False
    assert cov.seen("pre_busbar", "arm", "handling_damage", side) is True
    assert cov.seen("pre_busbar", "fixed", "handling_damage", [[-1, 69, 104], [1, 71, 105]]) is True
    assert cov.seen("pre_busbar", "fixed", "missing_pad", side) is None      # family not mapped here
    assert cov.seen("pre_busbar", "fixed", "handling_damage", [[50, 0, 0], [51, 1, 1]]) is None  # nothing required
    assert cov.seen("post_weld", "fixed", "handling_damage", side) is None   # no map for that stage


def test_a_second_setup_run_later_does_not_hide_the_first(tmp_path):
    from defectgen.dataset import read_index

    f = tmp_path / "index.jsonl"
    rows = [{"family": "a", "name": "x", "setups": {"fixed": {"outcome": "miss"}}},
            {"family": "a", "name": "y", "setups": {"fixed": {"outcome": "hit"}}},
            {"family": "a", "name": "x", "setups": {"fixed": {"outcome": "hit"}}},     # resumed: latest wins
            {"family": "a", "name": "x", "setups": {"arm": {"outcome": "hit"}}}]       # arm column, later
    f.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    idx = read_index(f)
    assert list(idx) == [("a", "y"), ("a", "x")]
    assert idx[("a", "x")]["setups"] == {"fixed": {"outcome": "hit"}, "arm": {"outcome": "hit"}}


# -- fixlist F11: the fixed+arm setup and the plan folder ------------------------------------

def _plan_folder(tmp_path, name, views):
    d = tmp_path / name
    d.mkdir()
    (d / "pre_busbar.plan.json").write_text(json.dumps({"views": views}))
    return d


def test_fixed_plus_arm_flies_the_fixed_pass_then_the_plan_as_each_setup_alone(tmp_path, monkeypatch):
    """fixed+arm is exactly the fixed setup's capture followed by the arm setup's
    captures from the given plan folder: same sensors, poses, seeds and speeds."""
    import defectgen.dataset as ds

    calls = []
    monkeypatch.setattr(ds.Scene, "from_groups", staticmethod(lambda g: "scene"))
    monkeypatch.setattr(ds, "fixed_baseline", lambda cfg: type("V", (), {"pose": "P0", "length": 400.0}))
    monkeypatch.setattr(ds, "line_scan", lambda scene, sensor, pose, length, seed, speed=None, rate=None:
                        calls.append(("sweep", sensor, str(pose), seed, speed)) or "r")
    monkeypatch.setattr(ds, "snapshot", lambda scene, pose, sensor, seed: calls.append(("snap", sensor, seed)) or "r")
    monkeypatch.setattr(ds.Capture, "from_scan", staticmethod(lambda r, name: name))
    eye = np.eye(4).tolist()
    plans = _plan_folder(tmp_path, "s1", [
        {"id": "snap_a", "sensor": "snapshot", "kind": "snapshot", "pose_mm": eye},
        {"id": "sw_b", "sensor": "keyence", "kind": "sweep", "pose_mm": eye, "length_mm": 80.0,
         "speed_mm_s": 200.0, "rate_hz": 2000.0}])
    out = {}
    for setup in ds.SETUPS:
        calls.clear()
        names = ds.scan_setup(setup, {}, "pre_busbar", None, 7, plans=plans)
        out[setup] = (names, list(calls))
    assert out["fixed"][0] == ["fixed"]
    assert out["arm"][0] == ["snap_a", "sw_b"]
    assert out["fixed+arm"][0] == ["fixed", "snap_a", "sw_b"]
    assert out["fixed+arm"][1] == out["fixed"][1] + out["arm"][1]
    assert out["arm"][1][1][4] == 200.0                                      # a fast sweep keeps its speed
    with pytest.raises(ValueError):
        ds.scan_setup("arm+fixed", {}, "pre_busbar", None, 7, plans=plans)


def test_a_1_5_patch_map_gives_the_fused_setup_what_either_pass_covers(tmp_path):
    np.savez(tmp_path / "pre_busbar.patches.npz",
             centroid=np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]]),
             classes=np.array(["handling_damage"]),
             required=np.array([[True, True]]),
             fixed=np.array([[True, False]]), arm=np.array([[False, True]]))
    cov = SetupCoverage(tmp_path)
    near_second = [[9, -1, -1], [11, 1, 1]]
    assert cov.seen("pre_busbar", "fixed", "handling_damage", near_second) is False
    assert cov.seen("pre_busbar", "fixed+arm", "handling_damage", near_second) is True


def test_a_resume_refuses_cases_scanned_from_another_plan(tmp_path):
    """v3 cases (1.5's plan, no stamp) and v4 cases (2.9's plan) must never share an index."""
    import defectgen.dataset as ds

    v3 = _plan_folder(tmp_path, "coverage", [{"id": "a"}])
    v4 = _plan_folder(tmp_path, "plan29", [{"id": "b"}])
    r = Recipe("pod", "fod", "fod", "pre_busbar", "presence", 0.4, 1, "L4_0.4_s0", {})

    def runner(setups, plans):
        run = object.__new__(ds.Runner)
        run.root, run.setups, run.plans = tmp_path / "out", setups, plans
        return run

    d = runner(["fixed+arm"], v4).case_dir(r)
    d.mkdir(parents=True)
    assert not runner(["fixed+arm"], v4).done(r)                            # nothing yet
    (d / "fixed+arm.score.json").write_text(json.dumps({"plan": ds.plan_stamp("fixed+arm", "pre_busbar", v4)}))
    assert runner(["fixed+arm"], v4).done(r)                                 # same plan: skip it
    with pytest.raises(RuntimeError):
        runner(["fixed+arm"], v3).done(r)                                    # another plan: refuse
    (v4 / "pre_busbar.plan.json").write_text(json.dumps({"views": [{"id": "c"}]}))
    with pytest.raises(RuntimeError):
        runner(["fixed+arm"], v4).done(r)                                    # plan file changed: refuse
    (d / "fixed.score.json").write_text("{}")
    assert runner(["fixed"], v3).done(r)                                     # the fixed pass flies no plan
    assert ds.plan_stamp("fixed", "pre_busbar", v4) is None


def test_scoring_again_keeps_what_it_does_not_work_out(tmp_path):
    """A second look's first readings were dropped by `--rescore` (1 Jan 2027)."""
    from dataclasses import asdict

    import defectgen.dataset as ds

    r = Recipe("pod", "fod", "fod", "pre_busbar", "presence", 0.4, 1, "L4_0.4_s0", {}, "must_find")
    d = tmp_path / "pod" / "fod" / r.name
    d.mkdir(parents=True)
    kept = {"measured": 0.1, "second_look": {"result": "NOK"}, "seconds": 9.0, "fixture": {"yaw_deg": 0.0},
            "plan": {"folder": str(_plan_folder(tmp_path, "p", [])), "sha": "x"}}
    (d / "case.json").write_text(json.dumps(asdict(r)))
    (d / "labels.json").write_text(json.dumps({"defects": []}))
    (d / "fixed+arm.score.json").write_text(json.dumps({"outcome": "old", **kept}))
    (d / "fixed+arm.report.json").write_text(json.dumps(
        {"result": "OK", "findings": [], "measurements": {}, "uncovered": {}, "stage": "pre_busbar"}))
    (tmp_path / "pod" / "index.jsonl").write_text(json.dumps(
        {"family": "fod", "name": r.name, "setups": {"fixed+arm": {"outcome": "old"}}}) + "\n")
    assert ds.rescore(tmp_path, "pod") == 1
    again = json.loads((d / "fixed+arm.score.json").read_text())
    assert again["outcome"] != "old" and {k: again[k] for k in kept} == kept


def test_the_plan_after_welding_sees_each_terminal_row_from_both_sides():
    """With the camera always on one side, the slot beside each terminal hid 1.4 % of weld drops
    from every pass; seven passes look from the other side, and only look (fixlist F32)."""
    from pathlib import Path

    folder = Path(__file__).resolve().parents[2] / "cloud" / "github" / "plans" / "s1"
    views = json.loads((folder / "post_weld.plan.json").read_text())["views"]
    assert len({v["id"] for v in views}) == len(views) == 19
    down = [(np.array(v["pose_mm"])) for v in views if v["kind"] == "sweep" and np.array(v["pose_mm"])[2, 2] < -0.99]
    for row in (-57.5, 57.5):                            # the laser line is 64 mm wide and more
        assert {round(p[0, 1]) for p in down if abs(p[0, 1]) > 0.99 and abs(p[1, 3] - row) < 20} == {-1, 1}
    assert {round(p[1, 1]) for p in down if abs(p[1, 1]) > 0.99} == {-1, 1}
    assert [v["id"] for v in views if not v.get("measures", True)] == [v["id"] for v in views[12:]]


def _look_report(findings, borderline):
    from defectgen.detect import DefectReport, Finding

    box = ((0, 0, 0), (1, 1, 1))
    return DefectReport("post_weld", [Finding(c, 1.0, (0, 0, 0), box, "a", f) for c, f in findings],
                        {"borderline": [{"feature": f, "part": part, "limit_name": k, "capture": cap}
                                        for f, part, k, cap in borderline]}, {}, [], "", {})


def test_a_second_look_only_where_it_could_change_the_verdict():
    """The arm flies a pass again when every finding is a weld reading within its margin of the
    limit. One clear defect, or a part other than a weld, rejects the module without it (fixlist F28)."""
    from defectgen.dataset import second_look

    views = [{"id": "a", "kind": "sweep"}, {"id": "b", "kind": "sweep"}, {"id": "s", "kind": "snapshot"}]
    near = ("seam 3", "seam", "arc_tol", "a")
    fly = lambda *a: [v["id"] for v in second_look(_look_report(*a), views)]
    assert fly([("weld_arc", "seam 3")], [near]) == ["a"]
    assert fly([("weld_arc", "seam 3"), ("short_weld", "seam 9")], [near, ("seam 9", "seam", "short_tol", "b")]) == ["a", "b"]
    assert fly([], []) == []
    assert fly([("weld_arc", "seam 3"), ("spatter", "raised region")], [near]) == []      # a clear defect too
    assert fly([("weld_arc", "seam 3"), ("short_weld", "seam 3")], [near]) == []          # on the same weld
    assert fly([("cell_placement", "cell 2")], [("cell 2", "cell", "pos_tol", "a")]) == []
    assert fly([("weld_arc", "seam 3")], [("seam 3", "seam", "arc_tol", "fixed")]) == []  # not a pass of the arm


def test_a_second_look_samples_between_the_first_passes_points():
    from defectgen import dataset as DS

    seen = []
    view = {"id": "a", "kind": "sweep", "pitch_mm": 0.1, "pose_mm": np.eye(4).tolist()}
    real, DS._fly = DS._fly, lambda scene, v, seed, name, shift: seen.append((seed, name, shift))
    spill, DS._spill = DS._spill, lambda cap, folder: cap
    try:
        import trimesh
        DS.fly_again([view], {"busbars": trimesh.creation.box()}, 7)
    finally:
        DS._fly, DS._spill = real, spill
    assert [n for _, n, _ in seen] == ["a~1", "a~2"]
    assert len({s for s, _, _ in seen} | {7}) == 3                       # new noise each time
    assert [round(s[1], 4) for _, _, s in seen] == [0.0333, 0.0667]      # thirds of a profile step


def test_the_exam_is_new_modules_with_known_answers():
    from defectgen.dataset import exam_cases, expected_truth, load_dataset_params, tolerance

    q, dp = load_dataset_params(), load_detect_params()
    exam, practice = exam_cases(q, dp), exam_cases(q, dp, "practice")
    bad, good = [r for r in exam if r.truth != "clean"], [r for r in exam if r.truth == "clean"]
    assert (len(bad), len(good)) == (q["tiers"]["exam"]["bad"], q["tiers"]["exam"]["good"])
    assert all(expected_truth(r) == "must_find" for r in bad)
    counts = [sum(r.family == f for r in bad) for f in q["families"]]
    assert max(counts) - min(counts) <= 1                                   # every family equally often
    # No seed twice, nor any the detector has been built on.
    old = {r.seed for r in pod_cases(q, dp) + clean_cases(q) + grr_cases(q, dp)}
    seeds = [r.seed for r in exam + practice]
    assert len(set(seeds)) == len(seeds) and not old & set(seeds)
    limit = {f: tolerance(fam, dp) for f, fam in q["families"].items()}
    for r in exam:
        extra = r.params["also"]
        assert all(q["families"][x["family"]]["stage"] == r.stage for x in extra)
        over = [x for x in extra if limit[x["family"]] is None or x["magnitude"] > limit[x["family"]]]
        assert len(over) <= (0 if r.truth == "clean" else 1)
    two = np.mean([any(limit[x["family"]] is None or x["magnitude"] > limit[x["family"]] for x in r.params["also"]) for r in bad])
    assert 0.17 < two < 0.23
    assert exam_cases(q, dp)[17] == exam[17]                                 # the same every time
    drops = [r.params["count"] for r in bad if r.family == "spatter"]        # one drop must be found too
    assert set(drops) == {1, 5} and 0.35 < drops.count(1) / len(drops) < 0.65


def test_an_exam_modules_other_deviations_are_really_in_it():
    from defectgen.config import load
    from defectgen.dataset import exam_cases, injectors_of, load_dataset_params
    from defectgen.detect import Reference
    from defectgen.module import collect_labels, injected_plan
    from defectgen.parts import load_all

    q, dp, cfg = load_dataset_params(), load_detect_params(), load()
    parts = load_all(cfg)
    r = next(r for r in exam_cases(q, dp, "practice") if r.family == "good_pre_weld")
    plan = injected_plan(r.stage, cfg, r.seed, injectors_of(r, q, dp, cfg, Reference(r.stage, cfg, parts=parts),
                                                            np.random.default_rng(r.seed)), parts)
    labels = json.loads(collect_labels(plan, r.seed, parts).to_json())
    assert {d["cls"] for d in labels["defects"]} == {"busbar_pose", "busbar_liftoff", "carrier_seating"}
    assert all(x["truth"] == "in_spec" and x["params"] for x in r.params["also"])


def test_no_exam_defect_sits_on_a_part_that_is_not_there():
    """A tilted terminal on a missing cell can't be found by any scanner: such a draw is refused."""
    from defectgen.config import load
    from defectgen.dataset import injectors_of, load_dataset_params

    q, dp, cfg = load_dataset_params(), load_detect_params(), load()
    for f, g, same in (("missing_cell", "terminal_tilt", ("k",)), ("missing_weld", "weld_arc", ("busbar", "cell"))):
        refused = 0
        for s in range(300):
            fam = q["families"][f]
            r = Recipe("t", f, fam["cls"], fam["stage"], fam["kind"], 1.0, s, "x",
                       {"also": [{"family": g, "magnitude": 1.0}]})
            try:
                injectors_of(r, q, dp, cfg, None, np.random.default_rng(s))
            except ValueError:
                refused += 1
                continue
            other = r.params["also"][0]["params"]
            assert [r.params[k] for k in same] != [other[k] for k in same]
        assert 0 < refused < 100


def test_an_exam_terminal_is_not_both_tilted_and_too_high():
    """A tilted terminal is stood back on its cell, which undoes its height error: two practice
    modules were labelled with a defect they did not have (fixlist F29)."""
    from defectgen.config import load
    from defectgen.dataset import injectors_of, load_dataset_params

    q, dp, cfg = load_dataset_params(), load_detect_params(), load()
    refused = 0
    for s in range(300):
        r = Recipe("t", "terminal_height", "terminal_height", "pre_busbar", "tolerance", 0.2, s, "x",
                   {"also": [{"family": "terminal_tilt", "magnitude": 0.03}]})
        try:
            injectors_of(r, q, dp, cfg, None, np.random.default_rng(s))
        except ValueError:
            refused += 1
            continue
        other = r.params["also"][0]["params"]
        assert (r.params["k"], r.params["polarity"]) != (other["k"], other["polarity"])
    assert 3 < refused < 40                                                 # 1 in 24


def test_a_missing_weld_does_not_renumber_the_others():
    """A missing weld is not among the labels' stitches, but the report still counts its place."""
    from defectgen.config import load
    from defectgen.dataset import measured, number_seams

    cfg = load()
    labels = {"seams": [{"busbar_index": b, "cell_index": c} for b, c in _seam_pairs(cfg) for _ in range(2)]}
    whole = [dict(s) for s in labels["seams"]]
    del labels["seams"][4:6]                                                # both stitches of the third joint
    number_seams(labels, cfg)
    assert [s["index"] for s in labels["seams"]] == [0, 1, 2, 3] + list(range(6, 48))
    b, c = whole[10]["busbar_index"], whole[10]["cell_index"]
    r = Recipe("t", "weld_arc", "weld_arc", "post_weld", "tolerance", 0.2, 1, "x", {"busbar": b, "cell": c})
    report = type("R", (), {"measurements": {"seams": {i: {"sagitta": i / 100} for i in range(48)}}})
    assert measured(report, r, labels, cfg) == pytest.approx(0.11)          # stitches 10 and 11
