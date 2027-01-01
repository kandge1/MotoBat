"""Detection (task 1.4): the fits on known answers, then the whole pipeline on
generated modules with one defect each, scanned for real.

The pipeline tests use one short profilometer sweep along the +Y terminal row,
over cells 3-8 -- enough to hold every feature tested, and quick. Each asserts
both halves: the defect is found, and nothing else is."""

from __future__ import annotations

import json

import numpy as np
import pytest

from defectgen.fit import fit_plane, min_area_rect, rigid_2d

# -- fits, against known answers -----------------------------------------------


def test_plane_fit_recovers_a_tilted_plane_through_outliers():
    rng = np.random.default_rng(0)
    xy = rng.uniform(-9, 9, (4000, 2))
    z = 101.0 + 0.01 * xy[:, 0] - 0.004 * xy[:, 1] + rng.normal(0, 0.001, 4000)
    z[:200] += rng.uniform(0.2, 0.5, 200)  # FOD, spatter: proud of the face
    plane, keep = fit_plane(np.column_stack([xy, z]))
    assert plane.z(0, 0) == pytest.approx(101.0, abs=2e-4)
    assert plane.tilt_deg == pytest.approx(np.degrees(np.arctan(np.hypot(0.01, 0.004))), abs=0.01)
    assert not keep[:200].any()


@pytest.mark.parametrize("yaw", [-30.0, 0.0, 0.4, 12.0])
def test_min_area_rect_recovers_centre_yaw_and_size(yaw):
    rng = np.random.default_rng(1)
    uv = rng.uniform([-9.25, -11.0], [9.25, 11.0], (20000, 2))
    th = np.radians(yaw)
    xy = uv @ np.array([[np.cos(th), np.sin(th)], [-np.sin(th), np.cos(th)]]) + [14.0, 57.5]
    r = min_area_rect(xy)
    assert (r.cx, r.cy) == pytest.approx((14.0, 57.5), abs=0.02)
    assert r.yaw_deg == pytest.approx(yaw, abs=0.05)
    assert sorted((r.ex, r.ey)) == pytest.approx([18.5, 22.0], abs=0.05)


def test_rigid_2d_from_two_points():
    th = np.radians(0.15)
    r_true = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    src = np.array([[-42.0, -57.5], [-42.0, 57.5]])
    dst = src @ r_true.T + [0.3, 0.2]
    r, t = rigid_2d(src, dst)
    assert np.allclose(r, r_true) and np.allclose(t, [0.3, 0.2])


def test_evaluation_says_what_each_finding_and_label_was():
    """Per finding (found / knock-on / false alarm) and per label (found /
    missed, and what was found there instead): what show_detections.py draws."""
    from defectgen.evaluate import evaluate, to_json

    def box(c):
        return ((c - 1.0, -1.0, 0.0), (c + 1.0, 1.0, 1.0))

    labels = {"defects": [{"cls": "fod", "location": [0, 0, 0.5], "bounds": box(0), "magnitude": 0.5},
                          {"cls": "fod", "location": [10, 0, 0.5], "bounds": box(10), "magnitude": 0.5},
                          {"cls": "missing_pad", "location": [20, 0, 0.5], "bounds": box(20), "magnitude": 1}]}
    findings = [{"cls": "fod", "bounds": box(0), "location": (0, 0, 0.5)},
                {"cls": "handling_damage", "bounds": box(20), "location": (20, 0, 0.5)},
                {"cls": "fod", "bounds": box(40), "location": (40, 0, 0.5)}]
    r = evaluate({"stage": "pre_busbar", "findings": findings}, labels)
    assert r["finding_verdicts"] == ["tp", "other", "fp"]
    assert [d["verdict"] for d in r["labels"]] == ["tp", "fn", "fn"]
    assert r["labels"][2]["found_there"] == ["handling_damage"]
    assert json.loads(to_json(r))["total"]["fp"] == 1


# -- the pipeline ---------------------------------------------------------------

o3d = pytest.importorskip("open3d")

from defectgen import defects as D  # noqa: E402
from defectgen.config import load  # noqa: E402
from defectgen.detect import Capture, Reference, detect, load_detect_params  # noqa: E402
from defectgen.weld import wander_kept  # noqa: E402
from defectgen.evaluate import evaluate  # noqa: E402
from defectgen.module import collect_labels, injected_plan, realise_groups  # noqa: E402
from defectgen.parts import load_all  # noqa: E402
from defectgen.scan import Scene, line_scan, looking_down, without_groups  # noqa: E402

CFG = load()


@pytest.fixture(scope="module")
def parts():
    return load_all(CFG)


@pytest.fixture(scope="module")
def refs(parts):
    cache = {}

    def get(stage):
        if stage not in cache:
            cache[stage] = Reference(stage, CFG, parts=parts)
        return cache[stage]

    return get


def sweep(groups, x0=-85.0, length=170.0):
    """One profilometer sweep along the +Y terminal row, at its reference
    distance: cells 3-8, which carry busbar 1 whole."""
    start = looking_down(x0, CFG.terminal_y, CFG.z_terminal_top + 245.0)
    return Capture.from_scan(line_scan(Scene.from_groups(groups), "profilometer", start, length), "prof")


def run(stage, injectors, parts, refs):
    plan = injected_plan(stage, CFG, 0, injectors, parts)
    labels = json.loads(collect_labels(plan, 0, parts).to_json())
    groups = {g: m for g, m in realise_groups(plan, parts).items() if g not in without_groups(stage)}
    report = detect([sweep(groups)], stage, refs(stage))
    return report, evaluate(report, labels)


def classes(report):
    return sorted(f.cls for f in report.findings)


def test_scan_points_carry_the_ray_they_came_from(parts):
    """The organised index: a line sensor's point lies in its own profile's
    laser plane, so detection can compare scan and golden ray by ray."""
    plan = injected_plan("pre_busbar", CFG, 0, (), parts)
    cap = sweep(realise_groups(plan, parts), length=10.0)
    pose = cap.poses[cap.index // cap.grid[1]]
    off = np.einsum("ni,ni->n", cap.points - pose[:, :3, 3], pose[:, :3, 1])
    assert np.abs(off).max() < 1e-9
    assert len(np.unique(cap.index)) == len(cap.index)


def test_stale_scans_are_refused_with_the_reason(tmp_path):
    """A scan records what it scanned; detection skips one that no longer
    matches the module rather than scoring it against the new labels."""
    from defectgen.detect import scan_problem
    from defectgen.scan import ScanResult, labels_fingerprint

    (tmp_path / "pre_busbar.labels.json").write_text('{"defects": []}')

    def save(name, index=True, **source):
        r = ScanResult("line_scan", np.zeros((3, 3)), np.zeros((3, 3)), np.ones(3), np.zeros(3, int), ["x"],
                       np.eye(4)[None], index=np.arange(3) if index else None,
                       grid=(1, 3) if index else None, source=source)
        return r.save(tmp_path / f"{name}.npz")

    ok = save("ok", stage="pre_busbar", include=["cmc"], labels=labels_fingerprint(tmp_path, "pre_busbar"))
    assert scan_problem(ok, tmp_path, "pre_busbar") == ("", {"cmc"})
    assert "ray index" in scan_problem(save("old", index=False), tmp_path, "pre_busbar")[0]
    assert "which module" in scan_problem(save("nosource"), tmp_path, "pre_busbar")[0]
    assert "stage pre_busbar, not post_weld" in scan_problem(ok, tmp_path, "post_weld")[0]
    (tmp_path / "pre_busbar.labels.json").write_text('{"defects": [{"cls": "fod"}]}')
    assert "regenerated" in scan_problem(ok, tmp_path, "pre_busbar")[0]


@pytest.mark.parametrize("stage", ["pre_busbar", "pre_weld", "post_weld"])
def test_a_clean_module_raises_nothing(stage, parts, refs):
    report, _ = run(stage, [], parts, refs)
    assert report.findings == []
    # One sweep sees one terminal row: nothing found is not a pass.
    assert report.uncovered and report.result == "INCOMPLETE"


def test_terminal_height_is_found_and_measured(parts, refs):
    # Cell 6 is in a flipped group, so its positive pad is on the +Y row.
    report, ev = run("pre_busbar", [D.terminal_height(6, "pos", dz=0.15)], parts, refs)
    assert classes(report) == ["terminal_height"]
    assert report.findings[0].magnitude == pytest.approx(0.15, abs=0.01)
    assert ev["total"]["tp"] == 1


def test_terminal_tilt_is_not_also_reported_as_height(parts, refs):
    report, ev = run("pre_busbar", [D.terminal_tilt(4, "neg", deg=0.5)], parts, refs)
    assert classes(report) == ["terminal_tilt"]
    assert report.findings[0].magnitude == pytest.approx(0.5, abs=0.05)


def test_cell_placement_from_one_pad(parts, refs):
    """The sweep sees one pad per cell, so pose comes from that pad's
    outline alone: its centre and its yaw."""
    report, ev = run("pre_busbar", [D.cell_placement(5, dx=0.3, dy=0.2, dtheta_deg=0.15)], parts, refs)
    assert classes(report) == ["cell_placement"]
    cell = report.measurements["cells"][5]
    assert cell["dyaw_deg"] == pytest.approx(0.15, abs=0.03)
    assert np.hypot(cell["dx"], cell["dy"]) == pytest.approx(np.hypot(0.3, 0.2), abs=0.05)


def test_reversed_polarity_is_told_by_the_fill_plug(parts, refs):
    report, ev = run("pre_busbar", [D.reversed_polarity(4)], parts, refs)
    assert classes(report) == ["reversed_polarity"]
    assert ev["total"] == pytest.approx({**ev["total"], "tp": 1, "fn": 0, "fp": 0})


def test_busbar_gap_is_measured_inside_one_capture(parts, refs):
    """The pad shows either side of the busbar, so its plane and the busbar's
    come from the same sweep: the gap needs no registration between views."""
    report, ev = run("pre_weld", [D.busbar_liftoff(1, gap=0.3)], parts, refs)
    assert classes(report) == ["busbar_liftoff"]
    assert report.findings[0].magnitude == pytest.approx(0.3, abs=0.01)


def test_seam_deviation_and_missing_weld(parts, refs):
    report, ev = run("post_weld", [D.missing_weld(1, 5), D.seam_deviation(1, 7, dy=0.4)], parts, refs)
    assert classes(report) == ["missing_weld"] * 2 + ["seam_deviation"] * 2
    assert ev["total"]["tp"] == 4 and ev["total"]["fp"] == 0
    for f in report.findings:
        if f.cls == "seam_deviation":
            assert f.magnitude == pytest.approx(0.4, abs=0.05)


def test_alignment_recovers_a_fixture_error_from_the_housing(parts, refs):
    """The whole module sits off its fixture. The line-scan sees the housing,
    so X, Y and yaw come back from the end-plate outlines and Z from ICP on
    the housing tops -- and the module still reads clean. X and Y are good to
    half the 0.1 mm profile pitch, the limit of locating an edge across the
    scan direction."""
    from defectgen.plan import rotation_z, translation

    m = translation(0.15, -0.10, 0.03) @ rotation_z(0.05)
    plan = injected_plan("pre_busbar", CFG, 0, (), parts)
    groups = {g: x.copy().apply_transform(m) for g, x in realise_groups(plan, parts).items()}
    start = looking_down(-CFG.module_l / 2 - 5, 0.0, CFG.z_terminal_top + 500.0)
    cap = Capture.from_scan(line_scan(Scene.from_groups(groups), "line_scan", start, CFG.module_l + 10), "line")
    report = detect([cap], "pre_busbar", refs("pre_busbar"))
    got = np.array(report.captures[0]["icp"]["translation_mm"])
    want = np.linalg.inv(m)[:3, 3]
    assert got[2] == pytest.approx(want[2], abs=0.002)
    assert np.abs(got[:2] - want[:2]).max() < 0.06
    assert report.findings == []


def test_step_band_marks_steps_and_holes_not_slopes():
    """The discontinuity band: a depth step and a hole's rim are edges, a
    gently tilted surface is not, and the band widens with misregistration."""
    from defectgen.detect import Golden, load_detect_params, step_band

    rows, cols, sp = 20, 20, 0.1
    r, c = np.mgrid[0:rows, 0:cols]
    z = 0.3 * sp * c.astype(float)          # tilted ~17 deg: never an edge
    z[:, 10:] += 1.0                        # a 1 mm step between columns 9 and 10
    keep = np.ones((rows, cols), bool)
    keep[15:18, 3:6] = False                # a hole (shadow)
    idx = np.flatnonzero(keep.ravel())
    pts = np.column_stack([c.ravel() * sp, r.ravel() * sp, z.ravel()])[idx]
    axis = np.tile([0.0, 0.0, 1.0], (len(idx), 1))
    gold = Golden(pts, idx, np.zeros(len(idx), np.int16), ["x"], axis, np.full(len(idx), sp * sp), sp)
    q = load_detect_params()["residual"]
    band = step_band(gold, (rows, cols), misreg=0.0, q=q).reshape(rows, cols)
    assert band[5, 9] and band[5, 10]               # the step
    assert band[16, 2] and band[14, 4]              # the hole's rim
    assert not band[5, 3] and not band[5, 16]       # the tilted plane, away from both
    wide = step_band(gold, (rows, cols), misreg=0.3, q=q).reshape(rows, cols)
    assert wide.sum() > band.sum() and wide[5, 6] and not band[5, 6]


def _surface(z_of_x, rows=12, cols=24, sp=0.1):
    """A golden capture of the surface z = f(x), looked at straight down."""
    from defectgen.detect import Golden

    r, c = np.mgrid[0:rows, 0:cols]
    x, y = c.ravel() * sp, r.ravel() * sp
    idx = np.arange(rows * cols)
    pts = np.column_stack([x, y, z_of_x(x)])
    axis = np.tile([0.0, 0.0, -1.0], (len(idx), 1))
    return Golden(pts, idx, np.zeros(len(idx), np.int16), ["x"], axis, np.full(len(idx), sp * sp), sp), (rows, cols)


def test_sideways_gain_is_the_slope_and_the_steeper_face_at_a_crease():
    """Looking straight down, a sideways shift d of the surface z = s x reads
    s d: the gain is the slope. Zero on a level top; at a wall's foot, the wall's."""
    from defectgen.detect import sideways_gain

    level, grid = _surface(lambda x: np.zeros_like(x))
    assert np.allclose(sideways_gain(level, grid, np.arange(len(level.index))), 0.0)
    steep, grid = _surface(lambda x: 2.0 * x)
    assert np.allclose(sideways_gain(steep, grid, np.arange(len(steep.index))), 2.0)
    crease, grid = _surface(lambda x: 2.0 * np.maximum(x - 1.0, 0.0))     # floor, then a 63 deg wall at x = 1
    foot = int(np.flatnonzero(np.isclose(crease.points[:, 0], 1.0) & np.isclose(crease.points[:, 1], 0.5))[0])
    assert sideways_gain(crease, grid, np.array([foot]))[0] == pytest.approx(2.0)


def test_a_steep_face_moved_within_registration_is_not_a_region():
    """§4B.6, 12 Nov 2026: a close-up snapshot read a cap recess's walls ~0.08
    mm off from a 0.027 mm sideways shift (slope ~3). A slope-2 face shifted by
    0.04 mm (reads 0.08) within a 0.05 mm registration is not a defect; a 0.08
    mm bump on a level top is."""
    from defectgen.detect import Capture, load_detect_params, residuals

    p = load_detect_params()
    for f, shift, want in ((lambda x: 2.0 * x, 0.04, 0), (lambda x: np.zeros_like(x), 0.0, 1)):
        gold, grid = _surface(f)
        pts = gold.points.copy()
        pts[:, 2] = f(pts[:, 0] - shift)
        if want:
            pts[np.hypot(pts[:, 0] - 1.2, pts[:, 1] - 0.6) < 0.35, 2] += 0.08
        cap = Capture("toy", pts, gold.index, grid, np.eye(4)[None], {})
        regions, _ = residuals(cap, gold, p, misreg=0.05)
        assert len([g for g in regions if g.kind == "raised"]) == want


def _bumped(surface, bumps, sd=0.01, seed=1, misreg=0.0, rows=150, cols=150):
    """Raised regions on a noisy scan of `surface` with rays set to given heights."""
    from defectgen.detect import Capture, load_detect_params, residuals

    gold, grid = _surface(surface, rows=rows, cols=cols)
    pts = gold.points.copy()
    pts[:, 2] += np.clip(np.random.default_rng(seed).normal(0.0, sd, len(pts)), -2.5 * sd, 2.5 * sd)
    for (rr, cc), h in bumps.items():
        pts[rr * cols + cc, 2] = gold.points[rr * cols + cc, 2] + h
    cap = Capture("toy", pts, gold.index, grid, np.eye(4)[None], {})
    regions, stats = residuals(cap, gold, load_detect_params(), misreg=misreg)
    return [g for g in regions if g.kind == "raised"], stats


def test_a_small_compact_group_is_a_region_on_its_summed_evidence():
    """Fixlist F8: spatter drops on dim copper put 2-5 rays over 5 sigma and
    6-8 over 3 sigma in compact blobs, and were lost ray by ray. A small
    compact group of rays over 3 sigma with two or more over 5 is a region.
    Noise alone makes nothing, nor does a lone strong ray."""
    flat = lambda x: np.zeros_like(x)
    s5, s4 = 8 * 0.01, 4 * 0.01
    drop = {(70, 70): s5, (70, 71): s5, (71, 70): s5, (71, 71): s5, (72, 71): s5}
    strict, stats = _bumped(flat, drop)
    assert strict == [] and stats["regions_grown"] == 0                # 5 rays: below min_points
    grown, stats = _bumped(flat, {**drop, (72, 72): s4})
    assert len(grown) == 1 and grown[0].n == 6 and stats["regions_grown"] == 1
    assert len(grown[0].core_scan_idx) == 5
    l4 = {(40, 40): s5, (40, 41): s5, (40, 42): s4, (41, 40): s4, (41, 41): s4, (41, 42): s4, (42, 41): s4}
    found, _ = _bumped(flat, l4)                                       # 2 strong + 5 weak in 3 x 3
    assert len(found) == 1 and found[0].n == 7
    alone, _ = _bumped(flat, {(30, 30): s5, (30, 31): 2.5 * 0.01})     # neighbours under 3 sigma
    assert alone == []
    noise, stats = _bumped(flat, {})
    assert noise == [] and stats["regions_grown"] == 0


def test_summed_evidence_never_makes_lines_chains_or_big_areas():
    """Fixlist F8, first form: growing over any weak area chained single
    strong rays along a foam pad's top into one-ray-wide 6-7 ray "fod" lines
    (arm regression, 13 Nov 2026). Not a line, not two pieces joined by a
    thin chain, not one strong ray, not a big weak area."""
    flat = lambda x: np.zeros_like(x)
    s5, s4 = 8 * 0.01, 4 * 0.01
    line = {(40, c): s5 for c in range(40, 44)} | {(40, 44): s4, (40, 45): s4}
    chain = {(100, 100): s5, (101, 100): s5, (100, 106): s5, (101, 106): s5} | {(100, c): s4 for c in range(101, 106)}
    one = {(120, 120): s5} | {(r, c): s4 for r in (120, 121) for c in (121, 122)} | {(121, 120): s4}
    big = {(r, c): s4 for r in range(60, 65) for c in range(100, 105)} | {(62, 102): s5, (62, 103): s5}
    for name, bumps in (("line", line), ("chain", chain), ("one strong ray", one), ("big area", big)):
        regions, stats = _bumped(flat, bumps)
        assert regions == [] and stats["regions_grown"] == 0, name


def test_summed_evidence_stays_off_edges():
    """A group with any ray within the step band (where misregistration
    lives) is not a region; the same group on open surface is."""
    step = lambda x: np.where(x >= 7.5, 1.0, 0.0)                        # a 1 mm step at column 75
    s5, s4 = 8 * 0.01, 4 * 0.01
    block = lambda c0: {(70, c0): s5, (70, c0 + 1): s5, (71, c0): s5, (71, c0 + 1): s5, (72, c0 + 1): s5,
                        (72, c0 + 2): s4}
    on_edge, _ = _bumped(step, block(72))
    assert on_edge == []
    open_, stats = _bumped(step, block(20))
    assert len(open_) == 1 and stats["regions_grown"] == 1


def _on_a_step(change, sd=0.002, misreg=0.05, seed=3):
    """Raised regions on a scan of a 1.5 mm step at x = 7.5, `change(x, y, z)` giving the scanned heights."""
    from defectgen.detect import Capture, load_detect_params, residuals

    gold, grid = _surface(lambda x: np.where(x >= 7.5, 1.5, 0.0), rows=150, cols=150)
    pts = gold.points.copy()
    pts[:, 2] = change(*pts.T) + np.random.default_rng(seed).normal(0.0, sd, len(pts))
    cap = Capture("toy", pts, gold.index, grid, np.eye(4)[None], {})
    return [g for g in residuals(cap, gold, load_detect_params(), misreg=misreg)[0] if g.kind == "raised"]


@pytest.mark.parametrize("past", [-0.15, 0.0, 0.1])
def test_a_drop_hanging_over_an_edge_is_found(past):
    """Fixlist F21: beyond a busbar's edge a drop's points were compared with the
    surface 1.5 mm down, read 1.8 mm tall, and were thrown out as an edge."""
    def drop(x, y, z):
        d2 = 0.3 ** 2 - (x - 7.45 + past) ** 2 - (y - 7.0) ** 2
        return np.where(d2 > 0, 1.5 + np.sqrt(np.maximum(d2, 0.0)), z)

    found = _on_a_step(drop)
    assert len(found) == 1 and found[0].proud
    assert found[0].peak == pytest.approx(0.3, abs=0.03)
    assert found[0].location[:2] == pytest.approx((7.45 - past, 7.0), abs=0.1)


def test_an_edge_moved_or_grazed_is_not_a_drop():
    """An edge out of place puts points on one face or the other, a grazing ray
    between them: never above the higher one."""
    moved = lambda x, y, z: np.where(x >= 7.5 - 0.1, 1.5, 0.0)
    bent = lambda x, y, z: np.where((x >= 7.5 - 0.2) & (np.abs(y - 7.0) < 0.5), 1.5, z)
    rng = np.random.default_rng(4)
    grazed = lambda x, y, z: np.where((x > 7.25) & (x < 7.5) & (np.abs(y - 7.0) < 0.4), rng.uniform(0.2, 1.5, len(x)), z)
    for change in (moved, bent, grazed):
        assert not any(g.proud for g in _on_a_step(change))


@pytest.mark.parametrize("run", [7, 60])
def test_a_line_of_snapshot_rays_that_changed_face_is_not_a_drop(run):
    """The first form of F21 looked one ray spacing round each point. In a close-up
    snapshot (rays 0.29 mm apart) the cap top's nearest golden ray was just beyond
    that, so seven rays along a cap's edge that landed on its top read as debris
    6 mm tall (handling_damage L2_0.1_s1, 30 Dec 2026)."""
    from dataclasses import replace

    from defectgen.detect import Capture, load_detect_params, residuals

    gold, grid = _surface(lambda x: np.where(x >= 8.85, 6.0, 0.0), rows=60, cols=60, sp=0.29)
    gold = replace(gold, spacing=0.285)                     # the capture's typical spacing; here rays are 0.29 apart
    pts = gold.points.copy()
    x, y = pts[:, 0], pts[:, 1]
    pts[(np.abs(x - 30 * 0.29) < 0.01) & (np.abs(y - 8.7) < 0.29 * run / 2), 2] = 6.0
    pts[:, 2] += np.random.default_rng(2).normal(0.0, 0.005, len(pts))
    cap = Capture("toy", pts, gold.index, grid, np.eye(4)[None], {})
    assert not any(g.proud for g in residuals(cap, gold, load_detect_params(), misreg=0.05)[0])


def test_noise_follows_the_returned_signal_and_a_defect_does_not_move_it():
    """Shot noise: dim rays are noisier. The fit must track it (a material-wide
    sigma made 5 sigma ~2 sigma on dim patches) and stay put when a defect's
    rays sit in the data."""
    from defectgen.detect import noise_vs_signal

    rng = np.random.default_rng(0)
    s = np.exp(rng.uniform(np.log(0.02), np.log(4.0), 60000))
    true = 0.03 * np.sqrt(np.maximum(0.5 / s, 1.0))
    r = rng.normal(0.0, true)
    fit = noise_vs_signal(r, s, 2000)
    for lo, hi in ((0.02, 0.05), (0.05, 0.2), (0.5, 4.0)):
        sel = (s >= lo) & (s < hi)
        ratio = np.median(fit[sel] / true[sel])
        assert 0.85 < ratio < 1.5, (lo, hi, ratio)
    r[:300] += 0.5                                   # a 300-ray dent anywhere in signal
    assert np.allclose(noise_vs_signal(r, s, 2000), fit, rtol=0.1)
    assert noise_vs_signal(r[:5000], s[:5000], 2000) is None


def _side_hit(scene: Scene, x: float, z: float) -> float:
    """Y where a ray along +Y from outside the -Y side first meets the module."""
    rays = o3d.core.Tensor([[x, -100.0, z, 0.0, 1.0, 0.0]], dtype=o3d.core.Dtype.Float32)
    return -100.0 + float(scene.raycaster.cast_rays(rays)["t_hit"].numpy()[0])


def test_the_module_as_measured_bulges_the_side_plate_a_measured_cell_pushes(refs, parts):
    """An in-spec cell 0.1 mm toward a side plate pushes the sheet out
    (settle.py). The module as measured must carry that bulge, or a side-on
    sweep reads it as hundreds of 'fod' regions (1.7 arm rerun, 13 Nov 2026)."""
    k, dy = 8, -0.1
    ref = refs("pre_busbar")
    plan = injected_plan("pre_busbar", CFG, 0, [D.cell_placement(k, dy=dy)], parts)
    built = Scene.from_groups({g: m for g, m in realise_groups(plan, parts).items() if g in ref.groups})
    move = np.eye(4)
    move[1, 3] = dy
    measured = ref.as_measured_scene({("cell", k): move}, {})
    x, z = CFG.cell_centre_x(k), (CFG.z_cell_bottom + CFG.z_cell_top) / 2
    nominal, real = _side_hit(ref.scene, x, z), _side_hit(built, x, z)
    assert real < nominal - 0.09                                    # the plate did bulge
    assert abs(_side_hit(measured, x, z) - real) < 0.01             # and the model knows
    far = CFG.cell_centre_x(2)                                      # not where no cell pushed
    assert abs(_side_hit(measured, far, z) - _side_hit(ref.scene, far, z)) < 1e-4


# -- registration from the housing strips (arm hardening, plan §4B.6) ----------

def _strip_obs(t, strip, at, axis, edge=100.0, whole=True, spacing=0.05):
    """What a strip outline would report for a module moved by `t` (scan =
    t @ design): the across-strip offset golden - scan at design point `at`."""
    g = np.array([*at, 1.0])
    s = t @ g
    yaw = np.degrees(np.arctan2(t[1, 0], t[0, 0]))
    return {"strip": strip, "axis": axis, "at": list(at), "offset": float(g[axis] - s[axis]), "whole": whole,
            "dyaw": float(-yaw), "edge": edge, "spacing": spacing}


def _planar_t(dx, dy, yaw_deg):
    th = np.radians(yaw_deg)
    t = np.eye(3)
    t[:2, :2] = [[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]]
    t[:2, 2] = dx, dy
    return t


P_ICP = {"icp": {"datum_min_edge": 20.0}}


def test_whole_strips_recover_the_placement():
    from defectgen.detect import solve_datum

    t = _planar_t(0.15, -0.10, 0.05)
    obs = [_strip_obs(t, "end -1", (-172.375, 0.0), 0, 147), _strip_obs(t, "end +1", (172.375, 0.0), 0, 147),
           _strip_obs(t, "side -1", (0.0, -74.75), 1, 333), _strip_obs(t, "side +1", (0.0, 74.75), 1, 333)]
    d, axes = solve_datum(obs, P_ICP)
    assert set(axes) == {"x", "y", "yaw"}
    corners = np.array([[x, y, 1.0] for x in (-177, 177) for y in (-75, 75)])
    back = corners @ (np.delete(np.delete(d, 2, 0), 2, 1) @ t).T
    assert np.abs(back - corners).max() < 2e-3


def test_a_strip_cut_by_the_view_fixes_nothing_and_unfixed_axes_stay():
    """A sweep along X sees a 40 mm piece of each end plate: its X still
    counts (both edges across the plate are real), Y does not exist there,
    and with no side strip whole Y stays at the fixture pose."""
    from defectgen.detect import solve_datum

    t = _planar_t(0.15, -0.10, 0.0)
    cut = _strip_obs(t, "side +1", (0.0, 74.75), 1, 333, whole=False)
    d, axes = solve_datum([_strip_obs(t, "end -1", (-172.375, 56.0), 0, 34), cut], P_ICP)
    assert "y" not in axes and d[1, 3] == 0.0
    assert d[0, 3] == pytest.approx(-0.15, abs=1e-6)


def _strip_points(x_span, y_span, step=0.05):
    x, y = np.meshgrid(np.arange(*x_span, step), np.arange(*y_span, step), indexing="ij")
    return np.c_[x.ravel(), y.ravel()]


@pytest.mark.parametrize("kind", ["side", "end"])
def test_a_locally_bowed_strip_does_not_move_the_datum(kind):
    """A cell set off its pitch bows the side plate out over a stretch. The
    strip's centreline is fitted per bin and the bowed bins dropped, so the
    datum keeps the placement and does not take up the cell's own shift."""
    from defectgen.detect import _strip_offset

    th, dx, dy = np.radians(0.01), 0.03, -0.05
    if kind == "side":
        gold, across, at = _strip_points((-160, 160), (74.0, 75.5)), 1, 0.0
    else:
        gold, across, at = _strip_points((171.6, 173.1), (-70, 70)), 0, 0.0
    rot = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    scan = gold @ rot.T + [dx, dy]
    along = 1 - across
    bow = np.abs(scan[:, along] - 10.0) < 20.0
    scan[bow, across] += 0.2 * np.cos((scan[bow, along] - 10.0) / 20.0 * np.pi / 2)
    offset, slope = _strip_offset(gold, scan, across, at, 2.0, 0.05)
    # The bow's shallow flanks, within a sample spacing of the line, stay in where
    # the edge sits on the sampling grid, as here (no noise): a few um on a 200 um
    # bow (one outline round the whole strip: 100 um).
    assert offset == pytest.approx(-(dx, dy)[across], abs=5e-3)
    # Yaw to within 20 urad: under 4 um at the module's far corner (177 mm).
    assert slope == pytest.approx(th if across == 0 else -th, abs=2e-5)


@pytest.mark.parametrize("bow_mm, centre", [(0.02, 10.0), (0.06, 10.0), (0.095, 130.0), (0.3, -150.0)])
def test_a_bow_smaller_than_a_sample_does_not_move_the_datum(bow_mm, centre):
    """A bow under a sample spacing (0.1 mm) used to stay in, and the noise of two outermost points
    moved every bin: the module lined up 0.008 mm off, and every cell read that much wrong (fixlist F26)."""
    from defectgen.detect import _strip_offset

    rng = np.random.default_rng(5)
    gold = _strip_points((-160, 160), (74.0, 75.5), 0.05)
    scan = gold + [0.03, -0.05]
    near = np.abs(scan[:, 0] - centre) < 33.0
    scan[near, 1] += bow_mm * np.clip(1.6 * np.cos((scan[near, 0] - centre) / 33.0 * np.pi / 2), 0, 1)
    scan += rng.normal(0, [0.0, 0.02], scan.shape)
    offset, slope = _strip_offset(gold, scan, 1, 0.0, 2.0, 0.1)
    assert offset == pytest.approx(0.05, abs=1.5e-3)
    assert slope == pytest.approx(0.0, abs=1.5e-5)


def test_a_sparse_strip_still_lines_up():
    """Too few points for narrow slices (a snapshot at 0.4 mm): whole bins, as before."""
    from defectgen.detect import _strip_offset

    gold = _strip_points((-160, 160), (74.0, 75.5), 0.4)
    offset, slope = _strip_offset(gold, gold + [0.0, 0.02], 1, 0.0, 2.0, 0.1)
    assert offset == pytest.approx(-0.02, abs=1e-6) and slope == pytest.approx(0.0, abs=1e-9)
    assert _strip_offset(gold[:6], gold[:6], 1, 0.0, 2.0, 0.1) is None


def test_the_load_is_registered_once_from_each_strips_best_view():
    from defectgen.detect import joint_datum

    t = _planar_t(0.15, -0.10, 0.05)
    a = [_strip_obs(t, "end -1", (-172.375, 0.0), 0, 147), _strip_obs(t, "side -1", (0.0, -74.75), 1, 333)]
    b = [_strip_obs(t, "end +1", (172.375, 0.0), 0, 147), _strip_obs(t, "side +1", (0.0, 74.75), 1, 333)]
    bad = dict(_strip_obs(t, "end -1", (-172.375, -21.0), 0, 30), offset=9.9)   # a corner seen at 60 deg
    d, used = joint_datum({"a": a, "b": b, "oblique": [bad]}, P_ICP)
    assert used == ["a", "b"]
    assert d[0, 3] == pytest.approx(-0.15, abs=2e-3)
    # One end strip alone fixes X and yaw but not Y: no joint registration.
    assert joint_datum({"a": a[:1]}, P_ICP) is None


def test_a_bead_stopped_short_within_tolerance_explains_its_bare_ends():
    from types import SimpleNamespace

    from defectgen.detect import _in_rect, short_bead_stretches

    q = {"bin": 0.25, "short_tol": 0.10}
    mids = np.arange(-6.875, 7.0, 0.25)              # bins over a 10 mm stitch plus 2 mm each side

    def prof(half):
        return {"mids": mids, "has": np.abs(mids) <= half, "u": [1.0, 0.0], "centre_xy": [10.0, 5.0],
                "length": 2 * half, "nominal_length": 10.0}

    gold = prof(5.0)
    seams = {0: SimpleNamespace(scan=prof(4.6), gold=gold)}           # 8 % short: in spec
    rects = short_bead_stretches(seams, q, 1.25)
    assert len(rects) == 2
    # The bare stretch, and the stop crater just inside the shortened bead ...
    inside = np.array([[10 + 4.8, 5.0], [10 - 4.8, 5.3], [10 + 4.0, 5.0]])
    # ... but not the bead's middle, nor beside the stitch.
    outside = np.array([[10 + 3.0, 5.0], [10 + 4.8, 7.0]])
    assert all(any(_in_rect(xy[None], r)[0] for r in rects) for xy in inside)
    assert not any(any(_in_rect(xy[None], r)[0] for r in rects) for xy in outside)
    # Past short_tol a short_weld finding must account for it, not this rule.
    assert short_bead_stretches({0: SimpleNamespace(scan=prof(4.0), gold=gold)}, q, 1.25) == []
    # A full-length bead leaves nothing bare.
    assert short_bead_stretches({0: SimpleNamespace(scan=prof(5.0), gold=gold)}, q, 1.25) == []


# -- v4's findings (30 Dec 2026) --------------------------------------------------

def _wall(n=4000, seed=0):
    """A side plate seen square-on by a 72 mm line: points on y = -75.5, normal -Y."""
    rng = np.random.default_rng(seed)
    pts = np.column_stack([rng.uniform(-177.5, 177.5, n), np.full(n, -75.5), rng.uniform(16.5, 88.5, n)])
    return pts, np.tile([0.0, -1.0, 0.0], (n, 1))


def test_a_wall_seen_square_on_cannot_turn_the_module():
    # v4 short_weld L6_0.3_s2: ICP turned a side-on sweep 9.3 deg about the plate's normal.
    from defectgen.detect import observable
    from defectgen.plan import rotation_z
    import trimesh

    pts, nrm = _wall()
    spin = trimesh.transformations.rotation_matrix(np.radians(9.3), (0, 1, 0))
    spin[:3, 3] = (0.4, 0.0, -0.5)
    out, free = observable(spin, pts, nrm, 177.5, 0.001)
    assert free == 3
    assert np.allclose(out, np.eye(4), atol=1e-9)
    # What the wall does hold -- its distance, and the module's roll and yaw -- is kept.
    held = trimesh.transformations.rotation_matrix(np.radians(0.02), (1, 0, 0)) @ rotation_z(0.03)
    held[1, 3] = 0.07
    out, _ = observable(held, pts, nrm, 177.5, 0.001)
    moved = lambda t: (pts @ t[:3, :3].T + t[:3, 3])[:, 1]          # noqa: E731
    assert np.abs(moved(out) - moved(held)).max() < 1e-4


def test_a_view_of_walls_and_tops_keeps_the_whole_correction():
    from defectgen.detect import observable
    import trimesh

    side, n_side = _wall()
    rng = np.random.default_rng(1)
    top = np.column_stack([rng.uniform(-177, 177, 4000), rng.uniform(-75, 75, 4000), np.full(4000, 105.0)])
    end = np.column_stack([np.full(400, 177.5), rng.uniform(-75, 75, 400), rng.uniform(4, 105, 400)])
    pts = np.vstack([side, top, end])
    nrm = np.vstack([n_side, np.tile([0.0, 0, 1], (4000, 1)), np.tile([1.0, 0, 0], (400, 1))])
    t = trimesh.transformations.euler_matrix(2e-4, 3e-4, 4e-4)
    t[:3, 3] = (0.05, -0.07, 0.03)
    out, free = observable(t, pts, nrm, 177.5, 0.001)
    assert free == 0 and np.array_equal(out, t)


def test_two_neighbouring_cells_do_not_explain_the_gap_between_them():
    # v4 missing_pad L0_1_s4: every cell read 0.05 mm off, so each edge had a 0.37 mm band, and the
    # two together covered over half of the 1.5 mm gap a missing pad left.
    from defectgen.detect import _near_one_part, _near_outline
    from defectgen.fit import Rect

    x = np.linspace(-0.70, 0.70, 141)
    gap = np.column_stack([x, np.zeros_like(x)])
    cells = [[(Rect(s * 14.0, 0.0, 0.0, 26.5, 148.0), 0.37), (Rect(s * 14.0 - 0.05, 0.0, 0.0, 26.5, 148.0), 0.37)]
             for s in (-1, 1)]
    none = np.zeros(len(x), bool)
    assert _near_outline(gap, cells[0] + cells[1]).mean() > 0.5         # pooled: the pad was dropped
    assert _near_one_part(gap, none, cells).mean() < 0.4                # one cell at a time: it is found
    # A sliver along one moved cell's edge is still that cell's (fixlist F10h).
    sliver = np.column_stack([np.full(50, 0.75 - 0.1), np.linspace(-20, 20, 50)])
    assert _near_one_part(sliver, np.zeros(50, bool), cells).all()
    assert not _near_one_part(sliver, np.zeros(50, bool), []).any()


def test_the_turned_fixed_station_places_an_edge_inside_the_profile_pitch():
    # Square on, a busbar's edges fall between the same two profiles and X reads in 0.05 mm steps.
    import trimesh
    from defectgen.coverage import FIXED_YAW_DEG, fixed_baseline
    from defectgen.plan import rotation_z

    v = fixed_baseline(load())
    square = rotation_z(-FIXED_YAW_DEG) @ v.pose
    assert np.allclose(square[:3, 1], [1, 0, 0])

    def worst(pose):
        err = []
        for dx in (0.0, 0.013, 0.031, 0.049, 0.077):
            bar = trimesh.creation.box((64.5, 12.0, 1.5)).apply_translation((dx, 0.0, 101.75))
            start = pose.copy()
            start[:3, 3] += pose[:3, 1] * (v.length / 2 - 40)
            r = line_scan(Scene.from_groups({"busbars": bar}), "line_scan", start, 80.0, seed=1)
            err.append(min_area_rect(r.points[r.points[:, 2] > 102.3][:, :2]).cx - dx)
        return np.ptp(err)
    assert worst(square) > 0.03
    assert worst(v.pose) < 0.01


# -- weld readings against known sizes (fixlist F17) ------------------------------

SEAM_STEP = {"fixed": (0.1, 0.07, 1.0, 0.010), "arm": (0.1, 0.0225, 0.0, 0.001)}   # along, across, yaw, noise


def _stitch_reading(pattern, seed, drop=None, **change):
    """One stitch of exactly known shape, sampled where that scanner's points fall
    (random phase, its noise), through measure_seam. `drop`: (along, across,
    radius) of a spatter drop half-sunk in whatever surface is there."""
    from types import SimpleNamespace

    from defectgen import weld
    from defectgen.config import load
    from defectgen.detect import Cloud, measure_seam
    from defectgen.fit import Rect
    from defectgen.plan import SeamPlan

    c, p = load(), load_detect_params()
    seam = SeamPlan(0, 0, np.zeros(3), **{"length": c.weld_stitch_l, "width": c.weld_stitch_w,
                                          "height": c.weld_bead_h, **change})
    beam = weld.trace(seam, c.weld_trace_step)
    along, across, yaw, noise = SEAM_STEP[pattern]
    rng = np.random.default_rng(seed)
    x = np.arange(-8.5, 8.5, along) + rng.uniform(0, along)
    y = np.arange(-2.4, 2.4, across) + rng.uniform(0, across)
    xy = np.stack(np.meshgrid(x, y, indexing="ij"), -1).reshape(-1, 2)
    a = np.radians(yaw)
    xy = xy @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    z = np.zeros(len(xy))
    near = (np.abs(xy[:, 0]) < 6.6) & (np.abs(xy[:, 1]) < 1.6)
    z[near] = weld._surface(c, seam, np.zeros(len(beam)), beam, weld.spot_sigma(c, seam.width), xy[near])[0]
    stands = 0.0
    if drop:
        bare = z
        d2 = drop[2] ** 2 - (xy[:, 0] - drop[0]) ** 2 - (xy[:, 1] - drop[1]) ** 2
        foot = z[np.argmax(d2)]
        z = np.where(d2 > 0, np.maximum(z, foot + np.sqrt(np.maximum(d2, 0.0))), z)
        stands = float((z - bare).max())        # above the bead: more than its radius on a slope
    flat = SimpleNamespace(z=lambda x, y: 0.0, residual=lambda pts: pts[:, 2])
    nominal = SimpleNamespace(start=(-6.0, 0.0, 0.0), end=(6.0, 0.0, 0.0), width=c.weld_stitch_w)
    read = measure_seam(Cloud(np.column_stack([xy, z + rng.normal(0, noise, len(z))])), nominal, flat,
                        Rect(0.0, 0.0, 0.0, 40.0, 12.0), np.eye(2), np.zeros(2), c, p)
    return {**read, "drop_stands": stands}


@pytest.mark.parametrize("pattern", ["fixed", "arm"])
@pytest.mark.parametrize("reading,sizes,change,tol", [
    ("crown_change", (-0.11, 0.11, 0.2), lambda c, v: {"height": c.weld_bead_h + v}, 0.004),
    ("width_change", (-0.22, 0.22), lambda c, v: {"width": c.weld_stitch_w * (1 + v)}, 0.02),
    ("sagitta", (-0.11, 0.08, 0.11), lambda c, v: {"arc_sagitta": v}, 0.010),
    ("short", (0.08, 0.11), lambda c, v: {"length": c.weld_stitch_l * (1 - v)}, 0.010),
    ("drift", (0.08, 0.11), lambda c, v: {"drift_amp": v / wander_kept(c, c.weld_stitch_w, 6.0)}, 0.010),
])
def test_a_weld_reads_its_own_size(pattern, reading, sizes, change, tol):
    """V5G read a 0.11 mm crown change as 0.094, an 11 % short weld as 8.5 or 10.6 %
    and nothing between, and a bow anywhere within 0.03 mm: every one of those
    sizes is within reach of these points."""
    from defectgen.config import load
    from defectgen.detect import bead_change

    q = load_detect_params()["seam"]
    gold = _stitch_reading(pattern, 0)
    clean = bead_change(_stitch_reading(pattern, 1), gold, q)
    assert abs(clean[reading]) < tol
    for i, size in enumerate(sizes):
        got = bead_change(_stitch_reading(pattern, 2 + i, **change(load(), size)), gold, q)
        assert got[reading] == pytest.approx(size, abs=tol)


def test_a_seam_is_read_by_the_view_that_samples_across_it():
    """An end sweep's laser line runs along the weld and samples across it every
    0.1 mm; the long sweep over the same stitch, every 0.02 mm. A view that sees
    only part of the stitch does not win by being finer."""
    from types import SimpleNamespace as N

    from defectgen.detect import Detector

    det = object.__new__(Detector)
    det.p = load_detect_params()
    view = lambda name, step, seen, support: (  # noqa: E731
        N(name=name), N(gold=N(spacing=0.1), seams={3: N(gold={"coverage": seen, "across_step": step}, support=support)}),
        None, None)
    per = [view("end", 0.1, 1.0, 9000), view("long", 0.0225, 0.98, 8000), view("cut", 0.0225, 0.4, 9500)]
    assert det._best_for_seam(per, 3, 0.25)[0].name == "long"
    assert det._best_for_seam(per, 4, 0.25) is None


# -- V5G's two rules (fixlist F19, F20) -------------------------------------------

@pytest.mark.parametrize("pattern,radius", [("arm", 0.15), ("arm", 0.3), ("fixed", 0.3)])
@pytest.mark.parametrize("across", [0.0, 0.5, -0.8])
def test_a_drop_on_or_beside_a_bead_is_found(pattern, radius, across):
    """V5G saw 0.3 mm drops beside beads at their full height and dropped them all,
    because anything there was put down to the bead's shape."""
    read = _stitch_reading(pattern, 5, drop=(1.7, across, radius))
    lumps = read["lumps"]
    assert len(lumps) == 1
    lo, hi = np.array(lumps[0]["lo"]), np.array(lumps[0]["hi"])
    assert ((lo + hi) / 2)[:2] == pytest.approx((1.7, across), abs=0.15)
    assert lumps[0]["height"] == pytest.approx(read["drop_stands"], abs=0.05)


@pytest.mark.parametrize("pattern", ["fixed", "arm"])
@pytest.mark.parametrize("change", [
    {}, {"arc_sagitta": 0.09}, {"drift_amp": 0.105}, {"width": 1.47}, {"width": 1.03}, {"height": 0.39},
    {"height": 0.21}, {"length": 10.9}])
def test_a_bead_shaped_differently_within_tolerance_is_not_a_drop(pattern, change):
    assert _stitch_reading(pattern, 6, **change)["lumps"] == []


def test_a_sweep_is_trusted_as_far_as_the_scan_that_placed_it():
    from defectgen.detect import misregistration

    placed = {"registered_axes": ["x", "y", "yaw"], "datum_spacing_mm": 0.1}
    tol = {"fixture_tol": 0.10, "placed_tol": 0.05}
    assert misregistration(placed, 0.2, **tol) == pytest.approx(0.05)          # side sweep, placed by the fixed pass
    assert misregistration({**placed, "datum_spacing_mm": 0.2}, 0.1, **tol) == pytest.approx(0.10)
    assert misregistration({"registered_axes": ["x"]}, 0.05, **tol) == 0.10    # Y and yaw still the fixture's


def test_a_finer_reference_scan_is_not_trusted_past_what_placement_reaches():
    """The arm alone places the module from its own 0.05 mm sweeps and leaves it up
    to 0.041 mm off. Allowed half a sample, 0.025, the end plates of a good module
    gave 2,655 false alarms (fixlist F22)."""
    from defectgen.detect import load_detect_params, misregistration

    q = load_detect_params()["residual"]
    arm = {"registered_axes": ["x", "y", "yaw"], "datum_spacing_mm": 0.05}
    allowed = misregistration(arm, 0.05, q["fixture_tol"], q["placed_tol"])
    assert allowed > 0.041                    # the worst placement error seen
    assert allowed < 0.1                      # and a 0.1 mm dent still shows (F19)


# -- V6G's false alarms (fixlist F23, F24) ----------------------------------------

def test_a_tilted_terminal_does_not_move_its_cell(parts, refs):
    """The top of a terminal tilted 0.93 degrees sits 0.1 mm to one side of its seat.
    Its cell was placed by it, and the module as measured then had a side plate
    pushed out that was not: 4 of 5 such modules in V6G."""
    report, _ = run("pre_busbar", [D.terminal_tilt(6, "pos", deg=0.93, axis="x")], parts, refs)
    assert classes(report) == ["terminal_tilt"]
    assert abs(report.measurements["terminals"]["6pos"]["dy"]) > 0.08       # the top did go sideways
    cell = report.measurements["cells"][6]
    assert np.hypot(cell["dx"], cell["dy"]) < 0.02


def test_a_part_tilted_on_its_seat_keeps_its_foot_and_meets_the_measured_top():
    from defectgen.detect import _plane_motion
    from defectgen.fit import Plane

    x, y, seat, top, tilt = 30.0, -57.5, 95.0, 101.0, np.radians(0.93)
    n = np.array([0.0, -np.sin(tilt), np.cos(tilt)])
    carried = np.array([x, y, seat + 0.2]) + (top - seat) * n               # lifted 0.2 mm onto its low edge
    gold = Plane(x, y, top, 0.0, 0.0, 0.0, 100)
    scan = Plane(*carried, 0.0, np.tan(tilt), 0.0, 100)
    move = _plane_motion(scan, gold, x, y, pivot_z=seat)
    assert (move @ [x, y, seat, 1.0])[:3] == pytest.approx((x, y, seat + 0.2), abs=1e-6)
    assert (move @ [x, y, top, 1.0])[:3] == pytest.approx(carried, abs=1e-6)
    # Without a seat it turns about its top, as a busbar or carrier plane does.
    assert (_plane_motion(scan, gold, x, y) @ [x, y, top, 1.0])[:2] == pytest.approx((x, y), abs=1e-6)


@pytest.mark.parametrize("w,shape_read,reported", [
    (0.68, True, False),         # the bow's crest, on a bead another capture read within tolerance
    (0.68, False, True),         # no capture read this bead's shape: nothing accounts for it
    (1.20, True, True)])         # beside the bead
def test_a_bead_read_by_one_capture_is_accounted_for_in_all(w, shape_read, reported):
    """From 60 degrees a sweep measured one stitch of a pair, and the other's 0.08 mm
    bow, in spec, read as spatter (3 of 5 modules in V6G)."""
    from types import SimpleNamespace as N

    from defectgen.detect import Detector, Region

    det = object.__new__(Detector)
    det.cfg, det.p, det.stage, det._motions = CFG, load_detect_params(), "post_weld", {}
    det._shape_read = {3} if shape_read else set()
    mids = np.arange(-7.875, 8.0, 0.25)
    stitch = {"mids": mids, "has": np.abs(mids) <= 6.0, "length": 12.0, "nominal_length": 12.0,
              "centre_xy": [70.0, -55.0], "u": [1.0, 0.0]}
    spot = np.array([70.0 + 4.4, -55.0 - w, 102.57]) + 0.05 * np.array(
        [[i, j / 4, 0.0] for i in range(-2, 3) for j in range(-2, 3)])
    view = lambda name, seams, pts: (N(name=name, points=pts), N(  # noqa: E731
        terminals={}, busbars={}, pads={}, carrier=None, seams=seams, gold=N(spacing=0.1)))
    bump = Region("raised", 25, 0.05, 0.067, "copper_weld", 0.0, tuple(spot.mean(axis=0)),
                  (tuple(spot.min(axis=0)), tuple(spot.max(axis=0))), np.arange(25), spot, 1.0, proud=True)
    per = [(*view("above", {3: N(gold=stitch, scan=stitch)}, np.zeros((0, 3))), [], {}),
           (*view("from the side", {}, spot), [bump], {})]
    findings = []
    det._regions(per, findings)
    assert [f.cls for f in findings] == (["spatter"] if reported else [])


def _pad(rng, centre, yaw, pitch, noise, soft=0.15):
    """A 17.5 x 34 mm pad as a laser line sees it: profiles `pitch` apart along X, points 0.07 mm
    apart in each along Y, with lateral noise along the line only. Its long edges are rounded: over
    the last `soft` mm, height noise decides which points still belong to the top face."""
    x = np.arange(-15, 15, pitch) + rng.uniform(0, pitch)
    y = np.arange(-25, 25, 0.07)
    xy = np.stack(np.meshgrid(x, y, indexing="ij"), axis=-1).reshape(-1, 2)
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    own = (xy - centre) @ np.array([[c, -s], [s, c]])
    top = 17.0 - rng.uniform(0, soft, len(xy))
    xy = xy[(np.abs(own[:, 0]) < 8.75) & (np.abs(own[:, 1]) < top)]
    return xy + np.c_[np.zeros(len(xy)), rng.normal(0, noise, len(xy))]


def test_a_face_is_placed_by_the_mean_of_its_edges_not_its_outermost_point():
    """Along the laser line, lateral noise moved a smallest enclosing rectangle by its one
    outermost point: 0.005 mm (1 sigma) on a terminal, up to 5 % of the 0.2 mm limit (fixlist F25)."""
    from defectgen.fit import edge_rect, min_area_rect

    rng = np.random.default_rng(3)
    old, new, old_yaw, new_yaw = [], [], [], []
    for _ in range(30):
        centre, yaw = rng.uniform(-0.2, 0.2, 2), rng.uniform(-0.3, 0.3)
        xy = _pad(rng, centre, yaw, 0.1, 0.02)
        rect = min_area_rect(xy)
        better = edge_rect(xy, rect, 0.1, 0.6, 0.5, 0.005)
        old.append(rect.cy - centre[1])
        new.append(better.cy - centre[1])
        old_yaw.append((rect.yaw_deg - yaw + 45) % 90 - 45)
        new_yaw.append((better.yaw_deg - yaw + 45) % 90 - 45)
        # Along the travel the edge sits on the profiles: a mean is no nearer, so it stays.
        assert better.cx == pytest.approx(rect.cx, abs=1e-3)
    assert np.std(new) < 0.5 * np.std(old), (np.std(new), np.std(old))
    assert np.sqrt(np.mean(np.square(new_yaw))) < 0.6 * np.sqrt(np.mean(np.square(old_yaw))), (new_yaw, old_yaw)


def test_edges_on_the_sampling_grid_are_recognised():
    from defectgen.fit import on_grid

    rng = np.random.default_rng(4)
    steps = np.where(np.arange(150) < 60, 0.0, 0.1) + rng.normal(0, 0.0005, 150)
    assert on_grid(steps, 0.005)
    assert not on_grid(rng.normal(0, 0.02, 150), 0.005)


@pytest.mark.parametrize("noise", [0.01, 0.02, 0.03])
def test_a_faces_tilt_does_not_keep_the_seed_planes(noise):
    """Points were picked once, near a plane through three of them. Near the band's width of
    noise the fit kept that plane's tilt: 0.02 deg (7 % of the limit) at 0.02 mm (fixlist F27)."""
    from defectgen.detect import Cloud, load_detect_params, measure_face

    p = load_detect_params()
    x, y = np.meshgrid(np.arange(-9.2, 9.2, 0.1), np.arange(-11, 11, 0.07), indexing="ij")
    worst = 0.0
    for seed in range(6):
        rng = np.random.default_rng(seed)
        a, b = np.tan(np.radians(rng.uniform(-0.4, 0.4, 2)))
        z = 100 + a * x + b * y + rng.normal(0, noise, x.shape)
        z += 0.4 * (np.hypot(x - 4, y - 5) < 1.2)                 # a speck on it
        face = measure_face(Cloud(np.c_[x.ravel(), y.ravel(), z.ravel()]), (0.0, 0.0), (9.25, 11.0), 100.0,
                            (-1.0, 1.0), p, p["fit"]["band"])
        true = np.array([-a, -b, 1.0]) / np.sqrt(a * a + b * b + 1)
        worst = max(worst, float(np.degrees(np.arccos(min(1.0, abs(face.plane.normal @ true))))))
    assert worst < 0.006


def test_a_faces_plane_does_not_climb_a_weld_bead_beside_it():
    """Re-picking points by the fit's own rms ran away: a pass at 60 degrees sees two narrow strips
    of a busbar with a bead's flank beside them, and the plane ended 0.06 mm off, so the crater
    ends of good welds read as spatter (31 Dec 2026, before F27 was finished)."""
    from defectgen.detect import Cloud, load_detect_params, measure_face

    p = load_detect_params()
    x, y = np.meshgrid(np.arange(-20, 20, 0.2), np.arange(-6, 6, 0.03), indexing="ij")
    rng = np.random.default_rng(1)
    flank = np.clip((y - 1.2) / 4.8, 0, 1)                        # flat, then a slope 0.15 mm up
    z = 100 + 0.15 * flank + rng.normal(0, 0.003, x.shape)
    face = measure_face(Cloud(np.c_[x.ravel(), y.ravel(), z.ravel()]), (0.0, 0.0), (20.0, 6.0), 100.0,
                        (-1.0, 1.0), p, p["fit"]["band"], shrink=0.5)
    assert abs(face.plane.z(0.0, -3.0) - 100) < 0.004
    assert np.degrees(np.arccos(min(1.0, abs(face.plane.normal[2])))) < 0.06


def test_a_face_the_view_cannot_see_is_not_measured_on_what_stands_there():
    """At 60 degrees a busbar's bright top returns nothing: the plane through its weld tops, 0.22 mm
    up, was taken for the busbar. The golden capture shows the design, so its face is at the design's height."""
    from defectgen.detect import Cloud, Measurer, load_detect_params

    m = Measurer.__new__(Measurer)
    m.p, m.band = load_detect_params(), 0.03
    x, y = np.meshgrid(np.arange(-20, 20, 0.2), np.arange(-6, 6, 0.05), indexing="ij")
    for z, seen in ((102.5, True), (102.72, False)):
        m.gold_cloud = m.scan_cloud = Cloud(np.c_[x.ravel(), y.ravel(), np.full(x.size, z)])
        assert (m.faces((0.0, 0.0), (20.0, 6.0), 102.5, (-1.0, 3.0)) is not None) == seen


def test_a_reading_within_its_margin_of_the_limit_rejects_and_is_listed():
    """The limit stays the drawing's; a reading closer to it than it can be off by rejects,
    and is listed for a second look (fixlist F28)."""
    from defectgen.detect import Detector, load_detect_params

    d = Detector.__new__(Detector)
    d.p, d._borderline = load_detect_params(), []
    d.p["seam"]["arc_tol"], d.p["cell"]["pos_tol"] = 0.10, 0.20
    d.p["margin"] = {"close_step": 0.05, "cell": {"pos_tol": 0.004}, "seam": {"arc_tol": [0.006, 0.02, 0.003]}}
    over = lambda v, part, key, **k: d._over(v, part, key, "cap", "x", **k)
    assert [over(v, "cell", "pos_tol") for v in (0.195, 0.197, 0.201, 0.25)] == [False, True, True, True]
    assert [b["reading"] for b in d._borderline] == [0.197, 0.201]                 # 0.25 is clear
    # A weld: read close, read by any other scan, and the mean of three close readings.
    assert [over(-0.095, "seam", "arc_tol", step=0.03), over(0.085, "seam", "arc_tol", step=0.08),
            over(0.095, "seam", "arc_tol", step=0.03, reads=3), over(0.098, "seam", "arc_tol", step=0.03, reads=3)] == \
        [True, True, False, True]
    # What something already found adds to a limit moves the limit, not the margin.
    assert not over(0.24, "cell", "pos_tol", extra=0.05)


def test_no_margin_is_as_wide_as_a_tenth_of_its_limit_on_close_readings():
    """A margin rejects good parts too: a wide one hides a reading that should be made better."""
    from defectgen.detect import load_detect_params

    p = load_detect_params()
    for part, keys in p["margin"].items():
        for key, m in (keys.items() if isinstance(keys, dict) else ()):
            assert 0 < (m[0] if isinstance(m, list) else m) <= 0.1 * p[part][key], (part, key)
            assert not isinstance(m, list) or (len(m) == 3 and 0 < m[2] <= m[0]), (part, key)


def test_a_busbar_is_placed_from_a_scan_that_places_its_ends():
    """A sweep square to the module has a busbar's ends on its profile grid, where both can jump a
    whole profile together: 0.1 mm of a 0.2 mm limit (fixlist F25). It sees more of the busbar, and
    is still only the second choice."""
    from types import SimpleNamespace as N

    from defectgen.detect import Detector, Pair, load_detect_params
    from defectgen.fit import Rect

    d = Detector.__new__(Detector)
    d.p = load_detect_params()

    def view(name, support, fine, seen=1.0, spacing=0.1):
        gold = N(rect=Rect(0.0, 0.0, 0.0, 148.4, 12.0, fine), n=1000)
        return N(name=name), N(gold=N(spacing=spacing), busbars={0: Pair(N(n=1000 * seen), gold, support)}), None, None

    best = lambda *views: (lambda b: b and b[0].name)(d._best(list(views), "busbars", 0, 0.20, fine=True))
    square, turned = view("square", 9000, False), view("turned", 5000, True)
    assert best(square, turned) == "turned"
    assert best(square) is None                                              # then any scan will do
    assert best(square, view("blind", 5000, True, seen=0.1)) is None
    assert best(square, view("coarse", 5000, True, spacing=0.3)) is None


@pytest.mark.parametrize("noise", [0.0, 0.02])           # the golden capture has none, a scan has
@pytest.mark.parametrize("size", [(148.4, 12.0), (18.5, 22.0)])
@pytest.mark.parametrize("across", [0.07, 0.0225])
def test_only_a_turned_scan_places_a_part_inside_its_sampling(noise, size, across):
    """On the points a scan really has. The first version of this flag asked whether every side was
    averaged, which no scan's ever are: the rules that needed it were tested with it set by hand,
    and never ran (fixlist F29)."""
    from defectgen.fit import edge_rect, min_area_rect

    f = load_detect_params()["fit"]
    rng = np.random.default_rng(2)

    def fine(turn):
        u, v = np.meshgrid(np.arange(-80, 80, 0.1), np.arange(-15, 15, across), indexing="ij")
        a = np.radians(turn)
        xy = np.column_stack([u.ravel() * np.cos(a) - v.ravel() * np.sin(a), u.ravel() * np.sin(a) + v.ravel() * np.cos(a)])
        xy = xy[(np.abs(xy[:, 0] - 0.013) < size[0] / 2) & (np.abs(xy[:, 1]) < size[1] / 2)]
        past = np.abs(xy - [0.013, 0.0]) - (np.array(size) / 2 - 1.5)         # corners rounded to 1.5 mm
        xy = xy[~((past > 0).all(axis=1) & (np.hypot(*past.T) > 1.5))]
        line = np.array([-np.sin(a), np.cos(a)])                              # noise is along the laser line only
        xy = xy + rng.normal(0, noise, (len(xy), 1)) * line if noise else xy
        return edge_rect(xy, min_area_rect(xy), f["edge_strip"], f["edge_reach"], f["edge_clear"], f["edge_noise"]).fine
    assert fine(1.0)
    assert not fine(0.0) and not fine(0.02)                                   # square, or as far off as a pallet puts it


def test_an_edge_half_on_one_line_and_half_on_the_next_does_not_place_a_part():
    """A snapshot's points are 0.28 mm apart. A terminal's side lay on one line of them for 37 strips
    and on the next for the other 37: the middle of the two is near neither, no strip counted as
    straight, and the detector stopped with an error on a good module (fixlist F31)."""
    from defectgen.fit import edge_rect, min_area_rect

    f = load_detect_params()["fit"]
    u, v = (g.ravel() for g in np.meshgrid(np.arange(-32, 33) * 0.284, np.arange(-38, 38) * 0.284 + 0.142, indexing="ij"))
    xy = np.column_stack([u, v])[(v > 0) | (u < 32 * 0.284 - 0.1)]
    rect = min_area_rect(xy)
    placed = edge_rect(xy, rect, f["edge_strip"], f["edge_reach"], f["edge_clear"], f["edge_noise"])
    assert not placed.fine
    assert np.allclose([placed.cx, placed.cy, placed.ex, placed.ey], [rect.cx, rect.cy, rect.ex, rect.ey])


def test_the_fixed_station_places_every_busbar_of_the_real_module(refs):
    """The flag above on the module's own shape. Rounded corners made it False for every busbar in
    every real scan, so after welding none of 980 readings came from the fixed scanner and 1 in 100
    was a whole profile off. A real 0.3 mm drop beside one was lost to that (fixlist F31)."""
    from defectgen.coverage import fixed_baseline
    from defectgen.detect import Measurer, _face_ok

    ref, p, v = refs("post_weld"), load_detect_params(), fixed_baseline(CFG)
    turned = Capture.from_scan(line_scan(ref.scene, "line_scan", v.pose, v.length), "fixed")
    square = Capture.from_scan(line_scan(ref.scene, "profilometer", looking_down(-85.0, CFG.terminal_y, CFG.z_terminal_top + 245.0),
                                         170.0), "sweep")
    for cap, want, least in ((turned, True, 5), (square, False, 1)):
        m = Measurer(ref, cap, ref.golden(cap), p, 0.01)
        m.run_busbars()
        seen = [b.gold.rect.fine for b in m.busbars.values() if _face_ok(b.scan, b.gold, p)]
        assert len(seen) >= least and all(f is want for f in seen), (cap.name, seen)


def _lumps_of_two_scans(finer_sees_it):
    """What `_lumps` reports of a 0.2 mm lump only the fixed scanner's reading of a bead has, when the
    arm's four times denser points there do or don't have a surface as high."""
    from types import SimpleNamespace as N

    from defectgen.detect import Detector

    rng = np.random.default_rng(1)
    spot = np.array([[x, y, 102.9] for x in (0.0, 0.1, 0.2) for y in (0.0, 0.08, 0.16)]) + rng.normal(0, 0.01, (9, 3))
    over = spot[:, 2] - 102.7                                        # the bead's own surface is at 102.7
    lump = {"lo": spot.min(0).tolist(), "hi": spot.max(0).tolist(), "height": float(over.max()), "area": 0.06,
            "points": 9, "at": spot, "over": over}
    gx, gy = np.mgrid[-0.5:0.7:0.05, -0.5:0.7:0.02]
    high = (np.hypot(gx - 0.1, gy - 0.08) < 0.2) * 0.2 * finer_sees_it
    dense = np.column_stack([gx.ravel(), gy.ravel(), 102.7 + high.ravel()]) + rng.normal(0, 0.001, (gx.size, 3))
    bead = lambda lumps, step: {9: N(scan={"lumps": lumps, "across_step": step}, gold=None)}
    per = [(N(name="fixed", points=spot), N(seams=bead([lump], 0.08)), None, None),
           (N(name="arm", points=dense), N(seams=bead([], 0.02)), None, None)]
    findings = []
    Detector.__new__(Detector)._lumps(per, findings)
    return [(f.cls, f.capture) for f in findings], per, lump


def test_a_drop_only_the_coarser_scan_sees_is_reported():
    """The arm's finer scan took a 0.3 mm drop on a weld's end for more weld; the fixed scanner had
    it, and was not believed (fixlist F28). The drop's surface is in the arm's points all the same."""
    from defectgen.detect import Detector

    found, per, lump = _lumps_of_two_scans(finer_sees_it=True)
    assert found == [("spatter", "fixed")]
    per[1][0].points = per[1][0].points[:3]                          # the finer scan hardly looked there
    assert not Detector._denied(lump, per[1][0])


def test_a_lump_the_finer_scan_has_nothing_at_is_noise():
    """Seven to nine of the fixed scanner's noisy points made a lump of 0.14-0.16 mm on 2 of 204 good
    modules. The arm's points at the same places lay on the bare weld (fixlist F31)."""
    assert _lumps_of_two_scans(finer_sees_it=False)[0] == []


def test_an_aligned_copy_of_a_scan_on_disk_stays_on_disk(tmp_path):
    """In memory, the aligned copies of a 20-scan module took detection past 9 GB (fixlist F32). A second
    look aligns the same scan again, while the first copy may still be open."""
    pts = np.random.default_rng(0).normal(0, 100, (5000, 3))
    np.save(tmp_path / "a.points.npy", pts)
    grid, poses = (50, 100), np.eye(4)[None]
    cap = lambda p: Capture("profilometer", p, np.arange(5000), grid, poses, {}, name="a")
    t = looking_down(3.0, 2.0, 1.0)
    want, scan = cap(pts).transformed(t), cap(np.load(tmp_path / "a.points.npy", mmap_mode="r"))
    first, again = scan.transformed(t), scan.transformed(t)
    assert type(want.points) is np.ndarray and isinstance(first.points, np.memmap)
    assert np.array_equal(first.points, want.points) and np.array_equal(again.points, want.points)
    assert first.points.filename != again.points.filename and np.array_equal(scan.points, pts)


def test_a_pass_that_only_looks_finds_drops_and_measures_nothing(parts, refs):
    """The passes flown for the slots beside the terminals hold the most points on every weld, so the
    welds were read from them, and worse: 0.16 mm of width read 0.187 (fixlist F32)."""
    from defectgen.plan import Particle

    def drop(plan, rng):
        seam = max((s for s in plan.seams if s.busbar_index == 1), key=lambda s: s.centre[0])
        p = Particle(centre=seam.centre + [0.0, 3.5, 0.0], radius=0.25, kind="spatter")
        plan.particles.append(p)
        plan.record("spatter", 0.25, p.centre, particle=p)

    plan = injected_plan("post_weld", CFG, 0, [drop], parts)
    at = plan.particles[-1].centre
    groups = {g: m for g, m in realise_groups(plan, parts).items() if g not in without_groups("post_weld")}
    short = sweep(groups, length=at[0] - 3.0 + 85.0)                      # ends before the drop
    start = looking_down(-85.0, CFG.terminal_y, CFG.z_terminal_top + 245.0)
    look = Capture.from_scan(line_scan(Scene.from_groups(groups), "profilometer", start, 170.0, seed=1, speed=50.0, rate=1000.0), "look")
    look.settings["look_only"] = True                                     # without it, the welds are read from `look`
    r = detect([short, look], "post_weld", refs("post_weld"))
    read_from = {s["capture"] for s in r.measurements["seams"].values()} | \
        {b["capture"] for b in r.measurements["busbars"].values() if "capture" in b}
    assert read_from == {"prof"}
    near = [f for f in r.findings if np.hypot(*(np.array(f.location)[:2] - at[:2])) < 1.0]
    assert [(f.cls, f.capture) for f in near] == [("spatter", "look")]


def test_a_small_shift_counts_in_a_turned_scan():
    """Half a sample was the rule for all. A cell 0.045 mm toward its side plate then stayed put in
    the module as measured, and the sheet it had pushed out read as 108 specks of dirt (fixlist F29)."""
    from defectgen.detect import Detector, load_detect_params

    d = Detector.__new__(Detector)
    d.p = load_detect_params()
    assert d._still(False, 0.1) == pytest.approx(0.05)
    assert 0.011 < d._still(True, 0.1) < 0.03
    assert d._still(True, 0.02) == pytest.approx(0.01)                      # never coarser than before


# -- drops at a weld's ends (fixlist F30) -----------------------------------------

def _end_lumps(pattern, seed, **kw):
    from defectgen.detect import end_lumps

    return end_lumps(_stitch_reading(pattern, seed, **kw), _stitch_reading(pattern, 0), load_detect_params()["seam"])


@pytest.mark.parametrize("pattern", ["fixed", "arm"])
@pytest.mark.parametrize("along,across,radius,length", [
    (-5.6, 0.15, 0.15, 12.0), (5.6, 0.5, 0.15, 12.0),           # on either end, on its middle and its flank
    (6.1, -0.2, 0.2, 12.0), (-6.05, -0.7, 0.23, 12.0),          # just past it, and beside its corner
    (5.1, 0.3, 0.2, 10.9)])                                     # on a weld that is a little short, and allowed to be
def test_a_drop_on_a_beads_end_is_found(pattern, along, across, radius, length):
    """All 8 drops missed on or beside welds by 31 Dec 2026 lay within 1 mm of an end, where the
    drop rule did not look. A module has five; with one alone it would have passed."""
    found = _end_lumps(pattern, 5, drop=(along, across, radius), length=length)
    assert len(found) == 1
    assert (found[0]["s"], found[0]["w"]) == pytest.approx((along, across), abs=0.2)


@pytest.mark.parametrize("pattern", ["fixed", "arm"])
@pytest.mark.parametrize("change", [
    {}, {"arc_sagitta": 0.1}, {"drift_amp": 0.1}, {"width": 1.5}, {"width": 1.0}, {"height": 0.4},
    {"height": 0.2}, {"length": 10.8}, {"length": 13.2}])
def test_a_beads_end_within_tolerance_is_not_a_drop(pattern, change):
    assert _end_lumps(pattern, 6, **change) == []


@pytest.mark.parametrize("fine", [1.0, 0.225])           # rays as far apart both ways; the arm's, closer along its line
@pytest.mark.parametrize("inside", [0.24, 0.3])
def test_a_drop_just_inside_an_edge_is_known_to_stand_on_it(inside, fine):
    """A 0.18 mm drop whose middle is 0.24 mm in from a busbar's edge was mostly outside the narrow
    band where drops on edges are looked for, and inside the wider one where whatever is left is
    put down to the edge: it fell between the two (fixlist F30)."""
    from defectgen.detect import Capture, load_detect_params, residuals

    from dataclasses import replace

    gold, grid = _surface(lambda x: np.where(x * fine >= 7.5 * fine, 1.5, 0.0), rows=150, cols=150)
    pts = gold.points.copy()
    pts[:, 0] = 7.5 + (pts[:, 0] - 7.5) * fine                       # squeezed about the edge, along x
    gold = replace(gold, points=pts, footprint=gold.footprint * fine)
    d2 = 0.18 ** 2 - (pts[:, 0] - 7.5 - inside) ** 2 - (pts[:, 1] - 7.0) ** 2
    scan = pts.copy()
    scan[:, 2] += np.sqrt(np.maximum(d2, 0.0)) + np.random.default_rng(3).normal(0.0, 0.002, len(pts))
    cap = Capture("toy", scan, gold.index, grid, np.eye(4)[None], {})
    found = [g for g in residuals(cap, gold, load_detect_params(), misreg=0.05)[0] if g.kind == "raised"]
    assert len(found) == 1 and found[0].proud
    assert found[0].peak == pytest.approx(0.18, abs=0.03)


def _beside_a_step(radius=0.0, out=0.0, moved=0.0, fine=0.225, seed=3):
    """Regions found on a 1.5 mm step whose edge is at x = 7.5, with a drop of `radius` whose middle is
    `out` mm beyond the edge on the lower side, or with the edge itself `moved` out that far."""
    from dataclasses import replace

    from defectgen.detect import Capture, load_detect_params, residuals

    gold, grid = _surface(lambda x: np.where(x * fine <= 7.5 * fine, 1.5, 0.0), rows=150, cols=150)
    pts = gold.points.copy()
    pts[:, 0] = 7.5 + (pts[:, 0] - 7.5) * fine                       # closer together along the laser line
    gold = replace(gold, points=pts, footprint=gold.footprint * fine)
    scan = pts.copy()
    scan[pts[:, 0] <= 7.5 + moved, 2] = 1.5
    d2 = radius ** 2 - (pts[:, 0] - 7.5 - out) ** 2 - (pts[:, 1] - 7.0) ** 2
    scan[:, 2] = np.maximum(scan[:, 2], np.sqrt(np.maximum(d2, 0.0)))
    scan[:, 2] += np.random.default_rng(seed).normal(0.0, 0.002, len(pts))
    cap = Capture("toy", scan, gold.index, grid, np.eye(4)[None], {})
    return [g for g in residuals(cap, gold, load_detect_params(), misreg=0.05)[0] if g.kind == "raised"]


@pytest.mark.parametrize("radius, out", [(0.209, 0.12), (0.15, 0.12), (0.3, 0.2), (0.15, 0.25)])
def test_a_drop_at_the_foot_of_an_edge_is_not_the_edge(radius, out):
    """It can't stand above a busbar's top, 1.5 mm higher, and lay within the band where whatever is
    left is put down to the edge: the one bad module of 78 that passed (fixlist F31)."""
    found = _beside_a_step(radius, out)
    assert len(found) == 1 and found[0].proud
    assert found[0].peak == pytest.approx(radius, abs=0.03)
    assert found[0].location[1] == pytest.approx(7.0, abs=0.05)


@pytest.mark.parametrize("moved", [0.0, 0.03, 0.05, 0.1, 0.2])
def test_an_edge_out_of_place_is_no_drop_at_its_foot(moved):
    assert not [g for seed in range(5) for g in _beside_a_step(moved=moved, seed=seed) if g.proud]


def _top_of_a_drop(radius=0.25, out=0.02, moved=0.0, patch=None, step=1.5, top=0.8, round_=0.0, seed=3):
    """Like `_beside_a_step`, seen as an arm pass sees it: profiles 0.05 mm apart, a point every 0.0225 mm, and of a
    drop only what is nearly level comes back. `patch`: the edge is `moved` only over this length of it, mm.
    `round_`: the upper edge is rounded off this far down."""
    from dataclasses import replace

    from defectgen.detect import Capture, load_detect_params, residuals

    gold, grid = _surface(lambda x: x * 0.0, rows=150, cols=150)
    pts = gold.points.copy()
    x, y = (pts[:, 0] - 7.5) * 0.5, (pts[:, 1] - pts[:, 1].mean()) * 0.225

    def face(edge):
        fall = np.clip((x - edge + round_) / max(round_, 1e-9), 0, 1) if round_ else 0.0
        return np.where(x <= edge, step - round_ * (1 - np.sqrt(1 - fall ** 2)) if round_ else step, 0.0)
    gold = replace(gold, points=np.column_stack([x, y, face(0.0)]), footprint=gold.footprint * 0.5 * 0.225,
                   spacing=0.05)
    z = face(np.where(np.abs(y) < patch / 2, moved, 0.0) if patch else moved)
    ball = np.sqrt(np.maximum(radius ** 2 - (x - out) ** 2 - y ** 2, 0.0)) if radius else np.zeros(len(x))
    back = ~((ball > z) & (ball < top * radius))
    scan = np.column_stack([x, y, np.maximum(z, ball) + np.random.default_rng(seed).normal(0.0, 0.0011, len(x))])
    cap = Capture("toy", scan[back], gold.index[back], grid, np.eye(4)[None], {})
    return [g for g in residuals(cap, gold, load_detect_params(), misreg=0.05)[0] if g.kind == "raised"]


@pytest.mark.parametrize("radius, out", [(0.3, 0.0), (0.25, 0.02), (0.25, 0.1), (0.2, 0.05), (0.2, 0.1)])
def test_the_top_of_a_drop_beside_a_wall_is_enough(radius, out):
    """Two drops no scan saw before had 22 and 13 points in the passes that look from the other side: 0.05 x 0.25
    and 0.05 x 0.14 mm, 0.2 mm up, and both were refused as too thin or too small (fixlist F32)."""
    found = _top_of_a_drop(radius, out)
    assert len(found) == 1 and found[0].proud and found[0].peak == pytest.approx(radius, abs=0.03)


def test_one_profile_is_not_enough_for_the_top_of_a_drop():
    """All that is clear of the wall is one profile, and that is what a grazed edge looks like too."""
    assert not _top_of_a_drop(0.25, -0.1)


@pytest.mark.parametrize("step", [0.15, 0.3, 1.0, 1.5])
@pytest.mark.parametrize("round_", [0.0, 0.1])
@pytest.mark.parametrize("patch", [None, 0.3, 0.6])
@pytest.mark.parametrize("moved", [0.0, 0.05, 0.1, 0.2])
def test_an_edge_out_of_place_is_never_the_top_of_a_drop(moved, patch, round_, step):
    """Whole, or only over a length as short as a drop."""
    found = [g for seed in range(3) for g in _top_of_a_drop(0.0, moved=moved, patch=patch, round_=round_, step=step, seed=seed)]
    assert not [g for g in found if g.proud], [(g.n, g.peak) for g in found]
