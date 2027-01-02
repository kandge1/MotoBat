"""Where small things can hide from the scans: particles and weld drops, and how many points each one gets.

    PYTHONPATH=defectgen/src python analysis/blind_spots.py STAGE [--kind fod|spatter] [--anywhere] [--extra] [--n 2000]

Scatters particles or drops of the must-find sizes over a good module (as the generator does, or with
--anywhere wherever one can come to rest), casts only the rays near each, through the frozen sensor model
(both occlusions, grazing cut, lost light), and counts the points each gets in its best view. Detection
needs points in ONE view: of the 60 particles judged by the V7G detector, all 44 with 8 points or more were
found and all 16 with fewer were missed (1 Jan 2027); no drop was found on fewer than 12 (147 found).
--extra adds straight-down passes one by one, the most useful first. Geometry only: whether the arm
reaches a pass is inspection_plan.py's job. About 30 s and 2 GB. Nothing is detected or changed.
"""
import argparse
import json
import logging
import sys
from pathlib import Path

import numpy as np

from defectgen import coverage as C
from defectgen import dataset as DS
from defectgen import defects as D
from defectgen import scan as SC
from defectgen.config import load
from defectgen.parts import load_all
from defectgen.plan import Particle

NEED = {"fod": 8, "spatter": 12}                # points in one view
SIZES = {"fod": (0.25, 0.6), "spatter": (0.15, 0.3)}    # must-find radii, mm, as the exam draws them
PLAN = Path("data/plan29/s1/arm_fixed")
CFG, (SENSORS, MATERIALS) = load(), SC.load_params()
PARTS = load_all(CFG)


def views(stage: str) -> list[dict]:
    """The fixed pass and the arm's plan."""
    f = C.fixed_baseline(CFG)
    out = [dict(id="fixed", kind="sweep", sensor="line_scan", pose=np.array(f.pose, float), length=f.length, pitch=0.1, light=1.0)]
    for v in json.loads((PLAN / f"{stage}.plan.json").read_text())["views"]:
        rate, speed = v.get("rate_hz"), v.get("speed_mm_s")
        out.append(dict(id=v["id"], kind=v["kind"], sensor=v["sensor"], pose=np.array(v["pose_mm"], float), length=v.get("length_mm"),
                        pitch=speed / rate if speed else SENSORS[v["sensor"]].get("profile_pitch"),
                        light=SENSORS[v["sensor"]]["reference_rate"] / rate if rate else 1.0))
    return out


def straight_down() -> list[dict]:
    """Candidate passes looking straight down, each way: along the module, and across it every 28 mm."""
    out, top, lx, ly = [], CFG.z_terminal_top, CFG.module_l + 20, CFG.module_w + 20
    for s in (1, -1):
        for y in (-57.5, -20, 20, 57.5):
            out.append((f"along x {'+' if s > 0 else '-'} at y {y:g}", [-s * lx / 2, y, top], [s, 0, 0], lx))
        for x in range(-154, 155, 28):
            out.append((f"along y {'+' if s > 0 else '-'} at x {x}", [x, -s * ly / 2, top], [0, s, 0], ly))
    return [dict(id=i, kind="sweep", sensor="profilometer", length=n, pitch=0.1, light=1.0,
                 pose=C.sweep_pose(at, np.array(a, float), np.array([0, 0, -1.0]), 245.0)) for i, at, a, n in out]


def scene(stage, centres=(), radii=(), kind="fod", injectors=()):
    plan = DS.injected_plan(stage, CFG, 1, list(injectors), PARTS)
    plan.particles += [Particle(centre=np.array(c, float), radius=float(r), kind=kind) for c, r in zip(centres, radii)]
    groups = {g: m for g, m in DS.realise_groups(plan, PARTS).items() if g not in DS.without_groups(stage)}
    mine = [p for p in plan.particles if p.kind == kind]
    return SC.Scene.from_groups(groups), np.array([p.centre for p in mine]), np.array([p.radius for p in mine])


def count(sc, v: dict, c: np.ndarray, r: np.ndarray) -> np.ndarray:
    """Points view `v` puts on each ball (centre c, radius r): scan.py's own geometry, for the rays near it."""
    k, pose = SENSORS[v["sensor"]], v["pose"]
    rot, n, rays = pose[:3, :3], np.zeros(len(c), int), []
    sweep = v["kind"] == "sweep"
    if sweep:
        d0 = k["reference_distance"]
        xs = np.linspace(-k["line_width"] / 2, k["line_width"] / 2, k["points"])
        eye2 = np.array([0, -d0 * np.tan(np.radians(k["triangulation_angle"])), 0]) @ rot.T
    else:
        w, h = (q // k["stride"] for q in k["resolution"])
        us, vs = (np.linspace(-t, t, m) for t, m in ((np.tan(np.radians(k["hfov"] / 2)), w), (np.tan(np.radians(k["vfov"] / 2)), h)))
        projector = pose[:3, 3] - rot[:, 0] * k["baseline"]
    for i, (x, y, z) in enumerate((c - pose[:3, 3]) @ rot):
        e = r[i] * 1.1
        if sweep:
            if abs(z - d0) > k["z_range"] + 1:
                continue
            s = np.arange(max(0, np.ceil((y - e) / v["pitch"])), min(v["length"], y + e) / v["pitch"] + 1e-9) * v["pitch"]
            s, u = np.meshgrid(s, xs[np.abs(xs - x * d0 / z) < e * d0 / z], indexing="ij")
            o = pose[:3, 3] + s.ravel()[:, None] * rot[:, 1]
            d, other = np.c_[u.ravel(), np.zeros(u.size), np.full(u.size, d0)], o + eye2
        else:
            if not k["working_distance"][0] <= z <= k["working_distance"][1]:
                continue
            u, w_ = np.meshgrid(us[np.abs(us - x / z) < e / z], vs[np.abs(vs - y / z) < e / z])
            d = np.c_[u.ravel(), w_.ravel(), np.ones(u.size)]
            o, other = np.broadcast_to(pose[:3, 3], d.shape), np.broadcast_to(projector, d.shape)
        if len(d):
            rays.append((o, (d / np.linalg.norm(d, axis=1, keepdims=True)) @ rot.T, other, np.full(len(d), i)))
    if not rays:
        return n
    o, d, other, who = map(np.concatenate, zip(*rays))
    t, normal, mat = sc.cast(o, d)
    hit = np.isfinite(t)
    p = o + d * np.where(hit, t, 0)[:, None]
    dist = np.linalg.norm(p - c[who], axis=1)
    ok = hit & (dist < r[who] * 1.02) & (dist > r[who] * 0.7)
    if sweep:
        ok &= np.abs((p - o) @ rot[:, 2] - d0) <= k["z_range"]
    else:
        q = (p - other) @ rot
        for a, f in ((0, "projector_hfov"), (1, "projector_vfov")):
            ok &= np.abs(q[:, a]) <= np.tan(np.radians(k[f] / 2)) * np.maximum(q[:, 2], 1e-9)
    to2 = other - p
    to2 /= np.linalg.norm(to2, axis=1, keepdims=True)
    cut = np.cos(np.radians(k["max_incidence"]))
    ok &= ((normal * -d).sum(1) >= cut) & ((normal * to2).sum(1) >= cut)
    j = np.flatnonzero(ok)
    j = j[sc.visible(p[j], other[j], normal[j])]
    lit, cam = (-d[j], to2[j]) if sweep else (to2[j], -d[j])
    s = SC.signal(MATERIALS, sc.material_names, mat[j], normal[j], lit, cam, k["band"]) * v["light"]
    np.add.at(n, who[j[(s >= k["min_signal"]) & (s <= k["saturation"])]], 1)
    return n


def scatter(stage, kind, n, anywhere, rng) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Centres, radii, and what each lies on ('' where not worked out)."""
    lo, hi = SIZES[kind]
    if kind == "spatter":
        _, c, r = scene(stage, kind=kind, injectors=[D.spatter(count=n // 20, radius=x) for x in rng.uniform(lo, hi, 20)])
        return c, r, np.full(len(c), "")
    empty, _, _ = scene(stage)
    if not anywhere:
        r = rng.uniform(lo, hi, n)
        at = np.array([DS._point_on(empty, rng, CFG, "aluminium_cap")[1] for _ in range(n)])
        return at + np.c_[np.zeros((n, 2)), r], r, np.full(n, "aluminium_cap")

    def fall(xy):
        t, normal, mat = empty.cast(np.c_[xy, np.full(len(xy), 160.0)], np.tile([0.0, 0.0, -1.0], (len(xy), 1)))
        return 160 - t, normal[:, 2], mat
    m = 3 * n                                       # many land on an edge or a slope and are dropped
    xy = np.c_[rng.uniform(-CFG.module_l / 2, CFG.module_l / 2, m), rng.uniform(-CFG.module_w / 2, CFG.module_w / 2, m)]
    r = rng.uniform(lo, hi, m)
    z, up, mat = fall(xy)
    ring = np.max([fall(xy + r[:, None] * [np.cos(b), np.sin(b)])[0] for b in np.arange(12) * np.pi / 6], axis=0)
    i = np.flatnonzero(np.isfinite(z) & (ring < z + 0.05) & (z > 80) & (up > 0.95))[:n]
    return np.c_[xy[i], z[i] + r[i]], r[i], np.array(empty.material_names)[mat[i]]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("stage", choices=["pre_busbar", "pre_weld", "post_weld"])
    ap.add_argument("--kind", choices=list(NEED), default="fod")
    ap.add_argument("--anywhere", action="store_true", help="particles wherever they can come to rest")
    ap.add_argument("--extra", action="store_true", help="add straight-down passes, the most useful first")
    ap.add_argument("--n", type=int, default=2000)
    a = ap.parse_args()
    if a.kind == "spatter" and (a.stage != "post_weld" or a.anywhere):
        sys.exit("weld drops: post_weld only, beside the welds")
    logging.disable(logging.WARNING)
    c, r, on = scatter(a.stage, a.kind, a.n, a.anywhere, np.random.default_rng(11))
    now = views(a.stage)
    vs = now + (straight_down() if a.extra else [])
    pts = np.zeros((len(c), len(vs)), int)
    for g in range(6):                              # a sixth at a time, so that they don't shade each other
        m = np.arange(len(c)) % 6 == g
        sc, cc, rr = scene(a.stage, c[m], r[m], a.kind)
        for j, v in enumerate(vs):
            pts[m, j] = count(sc, v, cc, rr)
    need = NEED[a.kind]
    ok, best = pts >= need, pts[:, :len(now)].max(1)
    have = ok[:, :len(now)].any(1)
    print(f"{a.stage}, {len(c)} x {a.kind}, radius {SIZES[a.kind]} mm, {len(now)} views")
    print(f"  no point at all {100 * (best == 0).mean():.1f} %, under {need} points in every view {100 * (~have).mean():.1f} %")
    row = np.abs(np.abs(c[:, 1]) - CFG.terminal_y) < 14
    for name, m in [("within 14 mm of a terminal row", row), ("elsewhere", ~row)] + [(f"on {k}", on == k) for k in np.unique(on) if k]:
        if m.any():
            print(f"    {name:32s} {100 * (~have[m]).mean():5.1f} % of {m.sum()}")
    left = list(range(len(now), len(vs)))
    while left and (gain := max((int((ok[:, j] & ~have).sum()), -j) for j in left))[0] > 0 and len(vs) - len(now) - len(left) < 10:
        have |= ok[:, -gain[1]]
        left.remove(-gain[1])
        print(f"  + {vs[-gain[1]]['id']:28s} -> {100 * (~have).mean():.2f} %")


if __name__ == "__main__":
    main()
