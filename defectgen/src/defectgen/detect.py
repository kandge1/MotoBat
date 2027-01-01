"""Detection: point clouds in, a DefectReport out (task 1.4, project_plan.md §4B.4).

    python -m defectgen.detect data/run --stage pre_busbar

The pipeline, per capture:

1. **Coarse align** -- the fixture pose. A module on its pallet sits at the
   3-2-1 datum (module_spec §10), so the sensor poses are already in the
   module frame to within the fixture's repeatability.
2. **Fine align, to the housing only** -- no defect moves it. Z, roll and
   pitch from point-to-plane ICP on the housing points against the golden
   capture (below); X, Y and yaw from the two end-plate outlines. Whole-module
   ICP was tried first and failed: a carrier seated high dragged it in Z, and
   from above it barely constrains X and Y (plan §4B.4, "As built").
3. **Golden capture** -- the *same rays* cast at the clean reference module for
   this stage, through the same frozen sensor model with the noise left off.
   It is what this capture would have returned from a perfect module. Every
   feature is measured on both and reported as the difference, f(scan) -
   f(golden), which cancels whatever the method itself gets wrong (chamfered
   edges, shadowed corners, sampling) because it gets it equally wrong on both.
4. **Per-feature measurement**, each within this one capture: terminal top
   planes (height, tilt) and outlines (cell pose), cell polarity, busbar top
   planes and outlines (pose), the busbar-to-pad gap at every terminal, the
   carrier top, and the bead profile along every weld stitch.
5. **Residual segmentation** -- ray by ray against the golden capture. Because
   the comparison is per ray, occlusion is handled exactly: a missing cell
   shows as rays that went 91 mm too far, not as points that happen to sit
   near some hidden CAD face.
6. **Classify** into the §4B.2 classes and emit a `DefectReport`.

Captures are then combined per feature by taking, for each feature, the
capture that saw it best *by design* -- the most golden points on it, which
does not depend on the defects. A feature no capture saw is listed as
uncovered rather than passed (that is the coverage question of task 1.5).

The detector never reads `ScanResult.truth` or `.material`: a `Capture` keeps
only what a real sensor returns. It does use the clean CAD (the golden
module) and the frozen sensor model, as a CAD-based inspection cell would.

Thresholds: configs/detect.yaml, fingerprinted by `detect_hash`.
"""

from __future__ import annotations

import hashlib
import json
import logging
import tempfile
import time
import warnings
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import numpy as np
import trimesh
import yaml

from .config import Config, load
from .fit import Plane, Rect, edge_rect, fit_line, fit_plane, min_area_rect, on_grid, ransac_plane, rigid_2d
from .groundtruth import Labels, Stage
from .module import (
    busbar_length,
    cell_transform,
    collect_labels,
    injected_plan,
    realise_groups,
    terminal_local,
)
from .parts import load_all
from .plan import rotation_z
from .scan import ScanResult, Scene, line_scan, load_params, snapshot, without_groups

CONFIG = Path(__file__).parent / "configs" / "detect.yaml"
log = logging.getLogger("defectgen.detect")


def load_detect_params(path: Path | None = None) -> dict:
    return yaml.safe_load(Path(path or CONFIG).read_text())


def detect_hash(path: Path | None = None) -> str:
    canon = json.dumps(load_detect_params(path), sort_keys=True)
    return hashlib.sha256(canon.encode()).hexdigest()


# -- inputs ------------------------------------------------------------------

@dataclass
class Capture:
    """What one sensor returned in one capture, and nothing else: points in
    the module (pallet datum) frame, the organised ray index, the sensor poses
    and how it was driven. Intensity is kept because real sensors return it."""

    sensor: str
    points: np.ndarray
    index: np.ndarray
    grid: tuple
    poses: np.ndarray
    settings: dict
    signal: np.ndarray | None = None
    params_hash: str = ""
    name: str = ""
    source: dict = field(default_factory=dict)   # what was scanned (ScanResult.source)

    @classmethod
    def from_scan(cls, r: ScanResult, name: str = "") -> "Capture":
        if r.index is None or r.grid is None:
            raise ValueError(
                "this scan has no ray index (saved before detection existed); "
                "rescan it with python -m defectgen.scan"
            )
        return cls(r.sensor, r.points, r.index, tuple(r.grid), r.poses, dict(r.settings),
                   r.signal, r.params_hash, name or r.sensor, dict(r.source))

    @classmethod
    def load(cls, path: Path | str) -> "Capture":
        return cls.from_scan(ScanResult.load(path), name=Path(path).stem)

    def transformed(self, t: np.ndarray) -> "Capture":
        """The same capture with a rigid transform applied to points and poses. Points mapped from a
        file stay so: the aligned copies of a 20-scan module, 3 GB, took detection past 9 GB."""
        pts = self.points @ t[:3, :3].T + t[:3, 3]
        if isinstance(self.points, np.memmap) and self.points.filename:
            # A new file each time: a second look aligns the same scan again.
            with tempfile.NamedTemporaryFile(dir=Path(self.points.filename).parent, suffix=".npy", delete=False) as f:
                np.save(f, pts)
            pts = np.load(f.name, mmap_mode="r")
        return Capture(self.sensor, pts, self.index, self.grid, t @ self.poses, self.settings,
                       self.signal, self.params_hash, self.name, self.source)


@dataclass
class Golden:
    """The noise-free capture of the clean reference through the same rays."""

    points: np.ndarray
    index: np.ndarray
    material: np.ndarray
    material_names: list
    axis: np.ndarray        # (N, 3) unit measuring direction, sensor into scene
    footprint: np.ndarray   # (N,) mm^2 of surface each ray stands for
    # Typical distance between neighbouring samples on the module, in the
    # coarser direction (mm). An outline places an edge only to about half of
    # it, so it decides which positions this capture can measure (capable()).
    spacing: float = 0.0


class Reference:
    """The clean module for one stage: the golden plan, its labels (nominal
    feature positions) and a raycasting scene of its visible body groups."""

    def __init__(self, stage: Stage, cfg: Config | None = None, include=(), parts=None,
                 run: Path | None = None, max_cached_points: int = 12_000_000):
        self.stage = stage
        self.cfg = cfg or load()
        if run is not None:
            # The golden module is built from the config, so it must be the
            # config the run was generated from.
            f = Path(run) / f"{stage}.labels.json"
            name = json.loads(f.read_text()).get("config_name") if f.is_file() else None
            if name is not None and name != self.cfg.name:
                raise ValueError(f"{run} was generated from config {name!r}, "
                                 f"the reference is {self.cfg.name!r}")
        self.parts = parts if parts is not None else load_all(self.cfg)
        plan = injected_plan(stage, self.cfg, 0, (), self.parts)
        self.plan = plan
        self.labels: Labels = collect_labels(plan, 0, self.parts)
        drop = without_groups(stage, include)
        self.groups = {g: m for g, m in realise_groups(plan, self.parts).items() if g not in drop}
        self.scene = Scene.from_groups(self.groups)
        # Golden captures by pose, least recently used first, bounded by the
        # points they hold. Unbounded, it grew with every new pose -- and in
        # the 1.7 dataset every scan has a fresh fixture placement, so every
        # aligned capture is a new pose: 12 GB and an OOM kill by case two.
        from collections import OrderedDict

        self._golden: OrderedDict = OrderedDict()
        self.max_cached_points = max_cached_points

    def part_box(self, ref: tuple, grow: float = 0.5) -> tuple:
        """Box around a placed part as designed -- all of it, e.g. a negative
        terminal's fill plug as well as its pad."""
        pl = self.plan.find(ref)
        c = trimesh.transform_points(trimesh.bounds.corners(self.parts[pl.part].bounds), pl.transform)
        return _box(c.min(axis=0), c.max(axis=0), grow=grow)

    @staticmethod
    def _key(cap: Capture) -> tuple:
        return (cap.sensor, json.dumps(cap.settings, sort_keys=True, default=str),
                np.round(cap.poses[0], 9).tobytes(), len(cap.poses))

    def forget(self, cap: Capture) -> None:
        """Drop this capture's golden from the cache: an aligned pose carries
        the scan's own fixture error and never comes back."""
        self._golden.pop(self._key(cap), None)

    def golden(self, cap: Capture) -> Golden:
        key = self._key(cap)
        if key in self._golden:
            self._golden.move_to_end(key)
            return self._golden[key]
        gold = self._cast(cap)
        _trim()
        # Cache it only if it fits the budget on its own: a full-length Keyence
        # sweep's golden (~10 M points) would otherwise sit in memory for good.
        if len(gold.points) <= self.max_cached_points:
            self._golden[key] = gold
            while sum(len(g.points) for g in self._golden.values()) > self.max_cached_points:
                self._golden.popitem(last=False)
        return gold

    def as_measured_scene(self, motions: dict, beads: dict) -> Scene:
        """The clean module with every measured part moved to where it was
        measured (see `as_measured`). Built once per detection: every capture
        is cast against the same one."""
        placements = [replace(pl, transform=motions[pl.ref] @ pl.transform) if pl.ref in motions else pl
                      for pl in self.plan.placements]
        moved_beads = {i: (b.copy().apply_transform(beads[i]) if i in beads else b)
                       for i, b in self.plan.beads.items()}
        plan = replace(self.plan, placements=placements, beads=moved_beads, overrides=dict(self.plan.overrides))
        # A cell moved toward a side plate pushes the sheet out (settle.py), so
        # the module as measured carries that bulge too. Without it an in-spec
        # cell 0.09 mm proud left its bulge as residual, ~tau deep, which noise
        # broke into hundreds of "fod" regions on the plate wherever a side-on
        # sweep saw it: 1,119 regions in 9 of the first 128 arm pod modules
        # (13 Nov 2026). Out of spec, the cell's own finding absorbed them.
        if any(ref[0] == "cell" for ref in motions):
            from .settle import _bulge_side_plates

            _bulge_side_plates(plan, self.parts)
        groups = {g: m for g, m in realise_groups(plan, self.parts).items() if g in self.groups}
        return Scene.from_groups(groups)

    def as_measured(self, cap: Capture, motions: dict, beads: dict, scene: Scene | None = None) -> Golden:
        """The same rays cast at the clean module with every part detection
        measured moved to where it was measured: `motions` maps a placement ref
        to a 4x4 correction in module coordinates, `beads` a seam index to one
        for its weld bead.

        The residual against this, not against the golden capture, is what no
        feature measurement explains. A part that moved within tolerance -- a
        carrier 0.1 mm high, a busbar on a 0.1 mm gap -- otherwise leaves its
        edges and shadows behind as residual regions (a 0.1 mm carrier left
        5,321 of them), since only a feature *finding* covered them."""
        return self._cast(cap, scene or self.as_measured_scene(motions, beads))

    def _cast(self, cap: Capture, scene: Scene | None = None) -> Golden:
        scene = scene or self.scene
        sensors, _ = load_params()
        cfg = sensors[cap.sensor]
        quiet = logging.getLogger("defectgen.scan")
        level = quiet.level
        quiet.setLevel(logging.WARNING)
        try:
            if cfg["kind"] == "line":
                s = cap.settings
                r = line_scan(scene, cap.sensor, cap.poses[0], s["length_mm"],
                              speed=s.get("speed_mm_s"), rate=s.get("rate_hz"))
            else:
                r = snapshot(scene, cap.poses[0], sensor=cap.sensor)
        finally:
            quiet.setLevel(level)
        if tuple(r.grid) != tuple(cap.grid):
            raise ValueError(f"golden grid {r.grid} does not match the capture's {cap.grid}")
        pts = r.truth
        if cfg["kind"] == "line":
            # Gather only the two pose columns each point needs: indexing the full
            # 4x4 per point built a 128 B/point copy (1.5 GB for a 12 M-point sweep).
            prof = r.index // r.grid[1]
            axis = r.poses[:, :3, 2][prof]
            depth = ((pts - r.poses[:, :3, 3][prof]) * axis).sum(axis=1)
            pitch = s.get("pitch_mm", cfg["profile_pitch"])
            spacing = cfg["line_width"] / (cfg["points"] - 1) * depth / cfg["reference_distance"]
            footprint = pitch * spacing
            coarse = max(pitch, float(np.median(spacing)))
        else:
            eye = r.poses[0][:3, 3]
            axis = pts - eye
            depth = np.linalg.norm(axis, axis=1)
            axis /= depth[:, None]
            h, w = r.grid
            fx = 2 * np.tan(np.radians(cfg["hfov"] / 2)) / (w - 1)
            fy = 2 * np.tan(np.radians(cfg["vfov"] / 2)) / (h - 1)
            footprint = (depth * fx) * (depth * fy)
            coarse = float(np.median(depth) * max(fx, fy))
        # Directions and footprints as float32 (positions stay float64): the
        # residual is a micron-scale difference projected on a unit vector.
        return Golden(pts, r.index, r.material.astype(np.int16), r.material_names, axis.astype(np.float32),
                      np.asarray(footprint, np.float32), coarse)


# -- alignment -----------------------------------------------------------------

# The module's own datum: the housing. Fixed parts no defect class moves, so
# registering to them measures everything else relative to the module (plan
# §9.7, last paragraph). Named by material, because that is what the golden
# capture knows about each ray: end plates and cooling plate are cast, the
# side plates are sheet (configs/materials.yaml).
DATUM_MATERIALS = ("aluminium_cast", "aluminium_sheet")
# mm off its line at which a stretch of a housing strip may still count as straight, however quiet the scan
DATUM_FLAT = 0.004
# in a capture's name: the same pass flown again, for a second look (dataset.second_look)
AGAIN = "~"


def looks_only(cap: "Capture") -> bool:
    """A pass the plan flew only to look for drops (`"measures": false` on its view). It sees
    the corners the other passes leave in shadow, so its residuals and lumps count, but it
    neither places the module nor measures a part. The passes down the terminal rows from the
    other side hold the most points on every weld, so each weld was read from them, and a bead
    0.16 mm too wide read 0.187, where the limit is 0.20 and 0.187 rejects (fixlist F32)."""
    return bool(cap.settings.get("look_only"))

# most times a face's plane picks its points again (`measure_face`)
PLANE_ROUNDS = 8


def icp(src_pts: np.ndarray, dst_pts: np.ndarray, ref: "Reference", p: dict) -> tuple[np.ndarray, dict]:
    """Point-to-plane ICP of `src_pts` onto `dst_pts` (plan §9.7): plain least
    squares to converge, then Tukey-weighted. Returns the 4x4 taking src to
    dst. Both are subsampled at random rather than voxel-averaged (which
    smears points across edges), and the target normals are the reference
    mesh's own face normals rather than estimates (which round edges off)."""
    import open3d as o3d

    q = p["icp"]
    rng = np.random.default_rng(0)
    src_pts = src_pts[rng.choice(len(src_pts), min(len(src_pts), q["points"]), replace=False)]
    dst_pts = dst_pts[rng.choice(len(dst_pts), min(len(dst_pts), q["points"]), replace=False)]
    near = ref.scene.raycaster.compute_closest_points(o3d.core.Tensor(dst_pts.astype(np.float32)))
    src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(src_pts))
    dst = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(dst_pts))
    dst.normals = o3d.utility.Vector3dVector(near["primitive_normals"].numpy().astype(float))
    reg = o3d.pipelines.registration
    crit = reg.ICPConvergenceCriteria(max_iteration=q["iters"])
    t = np.eye(4)
    out = None
    for corr, est in ((q["coarse_corr"], reg.TransformationEstimationPointToPlane()),
                      (q["max_corr"], reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=q["tukey"])))):
        out = reg.registration_icp(src, dst, corr, t, est, crit)
        t = np.asarray(out.transformation).copy()
    t, free = observable(t, dst_pts, np.asarray(dst.normals), ref.cfg.module_l / 2, q["min_observed"])
    return t, {"fitness": float(out.fitness), "rmse_mm": float(out.inlier_rmse), "unobserved_dof": free}


def observable(t: np.ndarray, pts: np.ndarray, normals: np.ndarray, arm: float, floor: float) -> tuple[np.ndarray, int]:
    """`t` with only the part of it that point-to-plane distances can see, and
    how many of the six degrees of freedom they cannot.

    A flat wall seen square-on looks the same slid along itself or turned about
    its own normal, so nothing holds ICP there and rounding decides where it
    ends. Usually that is no motion; in 4 of 510 post-weld side-plate sweeps it
    was a turn of up to 9.3 degrees, the golden capture then missed the plate's
    corners, and the real plate read as a "missing region" (v4, 30 Dec 2026).

    A small motion (v, w) moves the point p along its normal n by n.v + (p x n).w,
    so the 6x6 mean of those rows' outer products says how strongly each
    direction is held. Directions below `floor` are taken out of `t`: they keep
    the station's own pose. Rotations count as the movement they cause at `arm`
    mm, so all six are in mm (degeneracy as in Zhang, Kaess & Singh, ICRA 2016)."""
    from scipy.spatial.transform import Rotation

    rows = np.hstack([normals, np.cross(pts, normals) / arm])
    lam, vec = np.linalg.eigh(rows.T @ rows / len(rows))
    seen = vec[:, lam >= floor]
    free = 6 - seen.shape[1]
    if not free:
        return t, 0
    x = np.concatenate([t[:3, 3], Rotation.from_matrix(t[:3, :3]).as_rotvec() * arm])
    x = seen @ (seen.T @ x)
    out = np.eye(4)
    out[:3, :3] = Rotation.from_rotvec(x[3:] / arm).as_matrix()
    out[:3, 3] = x[:3]
    return out, free


def _in_plane(t: np.ndarray) -> tuple[np.ndarray, float]:
    """Split off the part of `t` that moves things within the XY plane:
    returns (the 4x4 with only Z, roll and pitch left, the yaw removed in deg)."""
    yaw = np.arctan2(t[1, 0], t[0, 0])
    keep = rotation_z(-np.degrees(yaw)) @ t
    keep[:2, 3] = 0.0
    return keep, float(np.degrees(yaw))


def datum_strips(cloud_scan: "Cloud", cloud_gold: "Cloud", cfg: Config, p: dict, band: float,
                 spacing: float) -> list[dict]:
    """The housing's top strips, fitted by outline on scan and golden alike:
    the two end-plate tops and the two side-plate tops, each over its middle
    span only. All four are flush at z_wall_top, and the side plates run the
    module's full length past the end plates, so an end-plate outline taken
    out to its corners runs on along the side plates to the edge of the search
    window -- an edge set by the window, fixed in the module frame, not by the
    part. That bias hid in 1.4 (an end plate read 0.045 of a 0.15 mm shift).

    Each strip counts across its own width only, where both edges are real
    drops: an end plate fixes X, a side plate Y, and either one's long edge
    yaw if `icp.datum_min_edge` or more of it is in view. A strip whose golden
    outline falls short of its design width by more than
    `fit.outline_slack` + 3 samples was cut by the view and counts for
    nothing."""
    end_x = cfg.module_l / 2 - cfg.end_plate_t / 2
    side_y = cfg.module_w / 2 - cfg.side_plate_t / 2
    keep_clear = 3.0                        # mm short of the corners, past the search margin
    strips = [("end", sign, (sign * end_x, 0.0), (cfg.end_plate_t / 2, cfg.end_plate_w / 2 - keep_clear))
              for sign in (-1, 1)]
    strips += [("side", sign, (0.0, sign * side_y),
                (cfg.module_l / 2 - cfg.end_plate_t - keep_clear, cfg.side_plate_t / 2)) for sign in (-1, 1)]
    slack = p["fit"]["outline_slack"] + 3 * spacing
    out = []
    for kind, sign, centre, half in strips:
        across = 0 if kind == "end" else 1          # module axis the strip's width runs along
        shrink = np.array([min(1.0, half[0] / 3), min(5.0, half[1] / 3)]) if kind == "end" else \
            np.array([5.0, min(1.0, half[1] / 3)])
        args = (centre, half, cfg.z_wall_top, (-1.0, 1.0), p, band)
        g = measure_face(cloud_gold, *args, shrink=shrink)
        sc = measure_face(cloud_scan, *args, shrink=shrink) if g else None
        if g is None or sc is None or sc.n < p["fit"]["min_fraction"] * g.n:
            continue
        square = abs(np.cos(np.radians(g.rect.yaw_deg))) > 0.7
        ext = (g.rect.ex, g.rect.ey) if square else (g.rect.ey, g.rect.ex)
        width = 2 * half[across]
        gc = np.array([g.rect.cx, g.rect.cy])
        line = _strip_offset(cloud_gold.src[g.idx, :2], cloud_scan.src[sc.idx, :2], across, gc[1 - across],
                             p["icp"]["datum_bin"], spacing, p["fit"]["edge_strip"], p["fit"]["edge_noise"])
        if line is None:
            continue
        offset, slope = line
        # A side strip's centreline is y(x), so its offset's slope is the yaw
        # between them; an end strip's is x(y), and a yaw tilts it the other way.
        dyaw = np.degrees(slope if kind == "side" else -slope)
        out.append({"strip": f"{kind} {sign:+d}", "axis": across, "at": gc.tolist(),
                    "offset": float(offset), "whole": bool(ext[across] >= width - slack),
                    "dyaw": float(dyaw), "edge": float(ext[1 - across]), "spacing": float(spacing)})
    return out


def _strip_offset(gold_xy: np.ndarray, scan_xy: np.ndarray, across: int, at: float, bin_w: float,
                  spacing: float, slice_w: float = 0.1, noise: float = 0.005) -> tuple[float, float] | None:
    """Offset (golden - scan) of a strip's centreline across its width, at
    `at` along it, and that offset's slope along it -- from a robust line
    through per-bin centrelines, not one outline round the whole strip.

    A side plate is 1.5 mm sheet, and a cell set off its pitch bows it out
    locally (settle.py). One rectangle round the strip moved with that bow:
    the datum then took up part of the cell's own shift and the cell read
    short (0.20 read 0.14 through a part view, 11 % lost in the fixed pass).
    Bins along the strip each give a centreline (midway between the two edges
    seen in the bin); a line is fitted to golden - scan, and bins further than
    3 robust sigma from it are dropped and the line refitted. Returns None if
    fewer than 5 bins are seen on both.

    Where the strip's width lies across the travel, its edges sit on the sampling
    grid (`fit.on_grid`), and a bin counts as off the line only from a sample
    spacing. Along the laser line that left the whole module up to 0.008 mm off, 4 %
    of the shift of a cell in it: small bows stayed in, and each bin rested on its two
    noisiest points (fixlist F26). There, a bin is the median over slices `slice_w`
    wide, the line starts from the straight half of the strip (least median of
    squares), and 3 sigma holds down to DATUM_FLAT."""
    along = 1 - across

    def centres(xy, width):
        k = np.floor(xy[:, along] / width).astype(np.int64)
        order = np.argsort(k, kind="stable")
        k, v = k[order], xy[order, across]
        keys, start, count = np.unique(k, return_index=True, return_counts=True)
        mid = (np.minimum.reduceat(v, start) + np.maximum.reduceat(v, start)) / 2
        return keys[count >= 4], mid[count >= 4]

    def bins(xy, fine):
        if not fine:
            return dict(zip(*(a.tolist() for a in centres(xy, bin_w))))
        k, mid = centres(xy, width)
        k = np.floor((k + 0.5) * width / bin_w).astype(np.int64)
        return {int(b): float(np.median(mid[k == b])) for b in np.unique(k) if np.count_nonzero(k == b) >= 5}

    if not len(gold_xy) or not len(scan_xy):
        return None
    width = max(slice_w, spacing)
    mids = centres(scan_xy, width)[1]
    fine = len(mids) >= 25 and not on_grid(mids, noise)
    g, s = bins(gold_xy, fine), bins(scan_xy, fine)
    common = sorted(set(g) & set(s))
    if len(common) < 5 and fine:            # too sparse for slices: whole bins
        fine, g, s = False, bins(gold_xy, False), bins(scan_xy, False)
        common = sorted(set(g) & set(s))
    if len(common) < 5:
        return None
    u = (np.array(common, float) + 0.5) * bin_w - at
    d = np.array([g[k] - s[k] for k in common])
    keep, flat = np.ones(len(u), bool), spacing
    if fine:
        # Every line through two bins at least a third of the strip apart; the best leaves the
        # smallest median error, whatever a bowed minority does.
        flat = DATUM_FLAT
        i, j = np.triu_indices(len(u), 1)
        far = u[j] - u[i] >= (u[-1] - u[0]) / 3
        i, j = i[far], j[far]
        slope = (d[j] - d[i]) / (u[j] - u[i])
        err = np.abs((d - d[i][:, None]) - slope[:, None] * (u - u[i][:, None]))
        median = np.median(err, axis=1)
        b = int(np.argmin(median))
        keep = err[b] <= max(3 * 1.4826 * median[b], flat)
    for _ in range(20 if fine else 3):
        coef = np.linalg.lstsq(np.c_[np.ones(keep.sum()), u[keep]], d[keep], rcond=None)[0]
        r = d - (coef[0] + coef[1] * u)
        mad = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep])))
        new = np.abs(r) <= max(3 * mad, flat)
        if new.sum() < 5 or (new == keep).all():
            break
        keep = new
    return float(coef[0]), float(coef[1])


def solve_datum(obs: list[dict], p: dict) -> tuple[np.ndarray, list[str]] | None:
    """In-plane correction (X, Y, yaw) mapping scan to reference, by least
    squares over whole-strip observations, small-angle: an end strip at
    (x, y) says  offset_x = tx - yaw * y,  a side strip  offset_y = ty + yaw * x,
    and a long edge  dyaw = yaw  (weighted by its length, so in mm like the
    rest). Axes no observation constrains stay at the fixture pose.
    Returns (4x4, axes fixed) or None if nothing is fixed."""
    rows, rhs = [], []
    for o in obs:
        if not o["whole"]:
            continue
        x, y = o["at"]
        rows.append([1.0, 0.0, -y] if o["axis"] == 0 else [0.0, 1.0, x])
        rhs.append(o["offset"])
    for o in obs:
        if o["edge"] >= p["icp"]["datum_min_edge"]:
            rows.append([0.0, 0.0, o["edge"]])
            rhs.append(np.radians(o["dyaw"]) * o["edge"])
    if not rows:
        return None
    a, b = np.array(rows), np.array(rhs)
    names = ["x", "y", "yaw"]
    use = [i for i in range(3) if np.abs(a[:, i]).max() > 1e-9]
    sol = np.zeros(3)
    sol[use] = np.linalg.lstsq(a[:, use], b, rcond=None)[0]
    tx, ty, th = sol
    out = np.eye(4)
    out[:2, :2] = [[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]]
    out[:2, 3] = tx, ty
    return out, [names[i] for i in use]


def joint_datum(per_capture: dict, p: dict) -> tuple[np.ndarray, list[str]] | None:
    """One in-plane correction for the whole load, from the housing strips
    any of its captures saw whole: for each strip, the finest such capture,
    then the one that saw most of it.
    Every capture of one load sees the same module in the same fixture
    placement, and the station knows where each capture was taken from, so
    the module is registered once -- as the fixed pass registers itself from
    all four strips in one sweep -- and views that see no strip whole (most
    arm views) inherit it. Assumes exact capture poses: robot pose error is
    not modelled yet. Returns (4x4, the captures used), or None unless X, Y
    and yaw are all fixed."""
    best: dict = {}
    for name, obs in per_capture.items():
        for o in obs:
            # Finest sampling first, then the most of the strip in view: a
            # square-on view of the whole strip, not a corner of it seen at 60 deg.
            if o["whole"] and (o["strip"] not in best or (o["spacing"], -o["edge"]) <
                               (best[o["strip"]][1]["spacing"], -best[o["strip"]][1]["edge"])):
                best[o["strip"]] = (name, o)
    d = solve_datum([o for _, o in best.values()], p)
    if d is None or set(d[1]) != {"x", "y", "yaw"}:
        return None
    return d[0], sorted({n for n, _ in best.values()})


def capable(gold: Golden, tol: float, p: dict) -> bool:
    """Can this capture place an edge well enough to judge a position against
    tolerance `tol`? Plan §3.7.3's rule of thumb: sample spacing <= tol / 2
    (`capability.spacing_per_tol`). Plane fits (heights, tilt, gap, carrier)
    average thousands of points and are not gated by this."""
    return gold.spacing <= p["capability"]["spacing_per_tol"] * tol + 1e-9


def housing_fit(cap: Capture, gold: Golden, ref: "Reference", p: dict) -> tuple[np.ndarray | None, dict]:
    """Z, roll and pitch from ICP on the housing only -- the rays the golden
    capture says land on it -- and this capture's housing strips
    (`datum_strips`), measured after that correction. Whole-module ICP was tried first and fails twice
    over: the dominant surface drags it (a carrier seated 0.3 mm high pulled
    the whole capture down 0.3 mm, hiding the defect and making every cap read
    0.3 mm low), and seen from above it barely constrains X, Y and yaw (a
    0.15 mm fixture shift came back 0.10 mm wrong). Returns (None, info) if
    the capture sees too little housing."""
    q = p["icp"]
    names = [i for i, n in enumerate(gold.material_names) if n in DATUM_MATERIALS]
    _, si, gi = np.intersect1d(cap.index, gold.index, assume_unique=True, return_indices=True)
    on = np.isin(gold.material[gi], names)
    info: dict = {"datum_points": int(on.sum()), "spacing_mm": gold.spacing}
    if on.sum() < q["min_datum_points"]:
        return None, info
    t3, fit = icp(cap.points[si[on]], gold.points[gi[on]], ref, p)
    info.update(fit)
    t, info["icp_yaw_dropped_deg"] = _in_plane(t3)
    # An outline places an edge to about half the sample spacing; a capture
    # too coarse for the tightest position tolerance (§3.7.3) registers no
    # in-plane axis from outlines.
    info["strips"] = []
    if capable(gold, min(p["cell"]["pos_tol"], p["busbar"]["pos_tol"]), p):
        moved = cap.transformed(t)
        info["strips"] = datum_strips(Cloud(moved.points), Cloud(gold.points), ref.cfg, p, p["fit"]["band"],
                                      gold.spacing)
    return t, info


def align(cap: Capture, gold: Golden | None, ref: "Reference", p: dict,
          fit: tuple | None = None, joint: tuple | None = None) -> tuple[np.ndarray, dict]:
    """Fine alignment of one capture to the module's datum: Z, roll and pitch
    from its own housing (`housing_fit`, or `fit` if already done); X, Y and
    yaw from the load's joint registration if there is one (`joint_datum`),
    else from this capture's own whole housing strips (`solve_datum`).

    Axes nothing registered keep the fixture (or robot) pose: absolute
    positions inherit that pose's error, relative ones -- height between
    adjacent terminals, busbar to pad, seam to busbar -- do not; the residual
    pass allows the fixture's tolerance there. Returns identity when the
    correction would move no point of the module more than `identity_tol`."""
    q = p["icp"]
    t, info = fit if fit is not None else housing_fit(cap, gold, ref, p)
    info = dict(info)
    strips = info.pop("strips", [])
    if t is None:
        info["datum"] = "housing not seen: fixture pose kept"
        info["registered_axes"] = []
        return np.eye(4), info
    own = solve_datum(strips, p)
    if joint is not None:
        t = joint[0] @ t
        info["datum"] = f"housing tops + strip outlines, registered once per load (from {', '.join(joint[1])})"
        info["registered_axes"] = ["x", "y", "yaw"]
    elif own is not None:
        t = own[0] @ t
        full = set(own[1]) == {"x", "y", "yaw"}
        info["datum"] = "housing tops + strip outlines" if full else \
            f"housing tops + strip outlines fixing only {', '.join(own[1])}; fixture pose kept on the rest"
        info["registered_axes"] = own[1]
    else:
        # The detector passes gold=None (it fits first, then aligns); only the
        # message needs the sampling then, and info carries it. A coarse sensor
        # (1.11's far standoff) found no strip and crashed here (16 Nov 2026).
        tol = min(p["cell"]["pos_tol"], p["busbar"]["pos_tol"])
        spacing = gold.spacing if gold is not None else info.get("spacing_mm", 0.0)
        coarse = spacing > p["capability"]["spacing_per_tol"] * tol + 1e-9
        info["datum"] = "housing tops only: fixture pose kept in X, Y, yaw" if strips or not coarse else \
            f"housing tops only: {info['spacing_mm']:.2f} mm sampling is too coarse for the strip outlines, " \
            "fixture pose kept in X, Y, yaw"
        info["registered_axes"] = []
    angle = np.arccos(np.clip((np.trace(t[:3, :3]) - 1) / 2, -1, 1))
    info.update(translation_mm=t[:3, 3].tolist(), rotation_mrad=float(angle * 1e3), transform=t.tolist())
    if np.linalg.norm(t[:3, 3]) + angle * ref.cfg.module_l / 2 < q["identity_tol"]:
        info["kept_fixture_pose"] = True
        return np.eye(4), info
    return t, info


def misregistration(icp: dict, spacing: float, fixture_tol: float, placed_tol: float) -> float:
    """How far an aligned capture may still sit from the module, mm: half a sample
    of the scan whose housing strips fixed X, Y and yaw, but at least `placed_tol`;
    else the fixture's own tolerance (an axis kept the fixture pose).

    That scan's sample, not this capture's own: a 0.2 mm side sweep placed by the
    0.1 mm fixed pass was allowed 0.1 mm, exactly the depth of the side-plate dents
    it then missed with 0.001 mm of noise (fixlist F19).

    At least `placed_tol`, because a finer scan does not place the module better in
    proportion: the arm's own 0.05 mm sweeps leave it up to 0.041 mm off, and held
    to 0.025 the whole end plates of good modules read as defects (fixlist F22)."""
    if {"x", "y", "yaw"} <= set(icp.get("registered_axes", [])):
        return max(icp.get("datum_spacing_mm", spacing) / 2, placed_tol)
    return max(spacing / 2, fixture_tol)


# -- point access ----------------------------------------------------------------

class Cloud:
    """Points sorted by X so an axis-aligned box crop is a binary search plus
    a mask over the slice, not a pass over millions of points."""

    def __init__(self, points: np.ndarray):
        self.src = points                   # what `box`'s indices (and Face.idx) index into
        self.order = np.argsort(points[:, 0], kind="stable")
        self.p = points[self.order]
        self.x = self.p[:, 0]

    def box(self, lo, hi) -> tuple[np.ndarray, np.ndarray]:
        """Points with lo <= p <= hi, and their indices into the original array."""
        a, b = np.searchsorted(self.x, [lo[0], hi[0]], side="left")
        q = self.p[a:b]
        m = (q[:, 1] >= lo[1]) & (q[:, 1] <= hi[1]) & (q[:, 2] >= lo[2]) & (q[:, 2] <= hi[2])
        return q[m], self.order[a:b][m]


def _outside(pts: np.ndarray, boxes) -> np.ndarray:
    keep = np.ones(len(pts), bool)
    for (x0, y0, x1, y1) in boxes:
        keep &= ~((pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1))
    return keep


@dataclass
class Face:
    """A fitted top face: its plane, its outline (if asked for) and which
    points of the capture lie on it."""

    plane: Plane
    rect: Rect | None
    n: int
    idx: np.ndarray


def height_noise(pts: np.ndarray, rows: np.ndarray) -> float:
    """The height noise (1 sigma) of a patch, whatever its shape: from how far each point
    stands off the middle of its two neighbours along the scan line. 0 if too few have both."""
    order = np.argsort(rows)
    rows, z = rows[order], pts[order, 2]
    mid = np.flatnonzero((rows[2:] - rows[:-2]) == 2)
    if len(mid) < 50:
        return 0.0
    return float(1.4826 * np.median(np.abs(z[mid + 1] - (z[mid] + z[mid + 2]) / 2)) / np.sqrt(1.5))


def measure_face(cloud: Cloud, centre, half, z_nom: float, window, p: dict, band: float,
                 exclude=(), outline: bool = True, shrink=None) -> Face | None:
    """Fit the near-horizontal face nominally centred at `centre` with
    half-extents `half` at height `z_nom`.

    Seed a plane from the core (the face shrunk by `shrink`, so a displaced
    part still covers it) by RANSAC, refine it by trimmed least squares, then
    take every point within `band` of it in the face grown by `margin` --
    those points are the face, and their outline is the part's outline.
    `exclude` removes XY boxes first (a busbar lying over a pad)."""
    f = p["fit"]
    shrink = f["shrink"] if shrink is None else shrink
    sx, sy = np.asarray(half, float) - np.broadcast_to(np.asarray(shrink, float), 2)
    cx, cy = centre
    zl, zh = z_nom + window[0], z_nom + window[1]
    core, rows = cloud.box((cx - sx, cy - sy, zl), (cx + sx, cy + sy, zh))
    keep = _outside(core, exclude)
    core, rows = core[keep], rows[keep]
    if len(core) < f["min_points"]:
        return None
    seed = ransac_plane(core, tol=band)
    if seed.sum() < f["min_points"]:
        return None
    plane, _ = fit_plane(core[seed], floor=band / 2)
    # The seed is a plane through three points and what lies near it. Where the noise
    # nears the band, a fit to those alone keeps most of the seed's tilt (0.02 deg at
    # 0.02 mm), so the plane picks its points again until they settle (fixlist F27).
    # How wide it reaches comes from this face's own noise, never from the fit's rms:
    # beside a weld bead that took in the bead, grew, and took in more.
    near, width = None, max(band, 4 * height_noise(core, rows))
    for _ in range(PLANE_ROUNDS):
        again = np.abs(plane.residual(core)) <= width
        if near is not None and np.array_equal(again, near):
            break
        near = again
        plane, _ = fit_plane(core[near], floor=band / 2)
    mx, my = np.asarray(half) + f["margin"]
    pts, idx = cloud.box((cx - mx, cy - my, zl), (cx + mx, cy + my, zh))
    keep = _outside(pts, exclude)
    pts, idx = pts[keep], idx[keep]
    on = np.abs(plane.residual(pts)) <= max(band, 4 * plane.rms)
    if on.sum() < f["min_points"]:
        return None
    rect = edge_rect(pts[on, :2], min_area_rect(pts[on, :2]), f["edge_strip"], f["edge_reach"],
                     f["edge_clear"], f["edge_noise"]) if outline else None
    return Face(plane, rect, int(on.sum()), idx[on])


# -- per-feature measurement -------------------------------------------------------

@dataclass
class Pair:
    """One feature measured the same way on the scan and on the golden capture."""

    scan: object
    gold: object
    support: int   # golden points on the feature: how well this capture saw it, by design


def _face_ok(scan: Face | None, gold: Face | None, p: dict) -> bool:
    return scan is not None and scan.n >= p["fit"]["min_fraction"] * gold.n


def _trim() -> None:
    """Hand freed memory back to the OS. glibc keeps large freed blocks, so a
    detection over many big captures crept up ~0.5 GB per sweep without it."""
    try:
        import ctypes

        ctypes.CDLL("libc.so.6").malloc_trim(0)
    except OSError:
        pass


@dataclass
class _Spacing:
    """What a released Measurer keeps of its golden capture."""

    spacing: float


class Measurer:
    """Every feature this capture can see, measured on scan and golden alike."""

    def __init__(self, ref: Reference, cap: Capture, gold: Golden, p: dict, noise: float):
        self.ref, self.cfg, self.p = ref, ref.cfg, p
        self.cap, self.gold = cap, gold
        self.scan_cloud, self.gold_cloud = Cloud(cap.points), Cloud(gold.points)
        self.band = max(p["fit"]["band"], 4 * noise)
        self.terminals: dict = {}
        self.busbars: dict = {}
        self.pads: dict = {}
        self.seams: dict = {}
        self.polarity: dict = {}
        self.caps: dict = {}
        self.carrier: Pair | None = None

    def release(self) -> None:
        """Drop what only measuring needed: the two sorted point copies and the
        golden capture (its sample spacing stays; the residual pass recasts).
        The fitted features stay. A full-length Keyence sweep is ~15 M points,
        and holding every capture's copies at once did not fit in 16 GB."""
        self.scan_cloud = self.gold_cloud = None
        self.gold = _Spacing(self.gold.spacing)

    def both(self, fn, *args, **kw) -> Pair | None:
        g = fn(self.gold_cloud, *args, **kw)
        if g is None:
            return None
        return Pair(fn(self.scan_cloud, *args, **kw), g, g.n if hasattr(g, "n") else 0)

    def faces(self, centre, half, z_nom: float, window, band: float | None = None, **kw) -> Pair | None:
        """A top face on both captures (`measure_face`), if this view sees it at all. The golden
        capture is of the design, so its face is at the design's height. Where it is not, the view
        saw something else: at 60 degrees a busbar's bright top sends no light back, and a plane
        through the weld beads on it, 0.22 mm up, was taken for it (fixlist F27)."""
        pair = self.both(measure_face, centre, half, z_nom, window, self.p, band or self.band, **kw)
        if pair is None or abs(pair.gold.plane.z(*centre[:2]) - z_nom) > self.p["fit"]["design_height"]:
            return None
        return pair

    # Terminals and cells ---------------------------------------------------

    def run_terminals(self) -> None:
        cfg = self.cfg
        half = (cfg.terminal_d / 2, cfg.terminal_w / 2)
        for t in self.ref.labels.terminals:
            pair = self.faces(t.centre[:2], half, t.top_z, (-0.75, 1.75), self.band)
            if pair is not None:
                self.terminals[(t.cell_index, t.polarity)] = pair

    def axes(self, idx: np.ndarray) -> np.ndarray:
        """Unit measuring direction (sensor into scene) of capture points `idx`."""
        cap = self.cap
        if len(cap.poses) > 1:
            return cap.poses[cap.index[idx] // cap.grid[1]][:, :3, 2]
        d = cap.points[idx] - cap.poses[0][:3, 3]
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def run_caps(self) -> None:
        """Points on each cell's cap, scan against golden: the evidence that a
        cell is there at all when a sweep covered only one of its terminals."""
        cfg = self.cfg
        for k in range(cfg.n_cells):
            cx = cfg.cell_centre_x(k)
            lo = (cx - cfg.cell_t / 2 + 1.0, -cfg.cell_w / 2 + 1.0, cfg.z_cell_top - 0.3)
            hi = (cx + cfg.cell_t / 2 - 1.0, cfg.cell_w / 2 - 1.0, cfg.z_cell_top + 0.3)
            n_gold = len(self.gold_cloud.box(lo, hi)[0])
            if n_gold >= self.p["fit"]["min_points"]:
                self.caps[k] = (len(self.scan_cloud.box(lo, hi)[0]), n_gold)

    def run_polarity(self) -> None:
        """Score the cap of every cell against two CAD hypotheses: as designed,
        and turned 180 degrees. The terminal pads land in the same places
        either way; the fill plug beside the negative pad does not.

        Each point is compared along its own measuring ray, not by distance
        to the nearest face: a cap point where a hypothesis puts the plug lies
        on that plug's bottom face, so nearest-face distance would charge
        nothing for a plug that is not there. Along the ray, the hypothesis
        says the surface should be 5 mm nearer, and that is charged."""
        import open3d as o3d

        cfg, q = self.cfg, self.p["polarity"]
        parts = self.ref.parts
        for k in range(cfg.n_cells):
            if not any(key[0] == k for key in self.terminals):
                continue
            cx = cfg.cell_centre_x(k)
            pts, idx = self.scan_cloud.box(
                (cx - cfg.cell_t / 2 + 0.5, -cfg.cell_w / 2 + 0.5, cfg.z_cell_top - 0.5),
                (cx + cfg.cell_t / 2 - 0.5, cfg.cell_w / 2 - 0.5, cfg.z_terminal_top + 1.0))
            if len(pts) < self.p["fit"]["min_points"]:
                continue
            if len(pts) > q["max_points"]:
                pick = np.random.default_rng(k).choice(len(pts), q["max_points"], replace=False)
                pts, idx = pts[pick], idx[pick]
            axis = self.axes(idx)
            back = 20.0
            rays = np.hstack([pts - axis * back, axis]).astype(np.float32)
            scores = []
            for turn in (0.0, 180.0):
                t = rotation_z(turn, about=(cx, 0.0, 0.0)) @ cell_transform(cfg, k)
                meshes = [parts["cell_can"].copy().apply_transform(t)]
                for pol in ("pos", "neg"):
                    meshes.append(parts[f"terminal_{pol}"].copy().apply_transform(t @ terminal_local(cfg, pol)))
                m = trimesh.util.concatenate(meshes)
                scene = o3d.t.geometry.RaycastingScene()
                scene.add_triangles(o3d.core.Tensor(m.vertices.astype(np.float32)),
                                    o3d.core.Tensor(m.faces.astype(np.uint32)))
                hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
                d = np.abs(np.where(np.isfinite(hit), hit, np.inf) - back)
                scores.append(float(np.minimum(d, q["truncate"]).sum()))
            self.polarity[k] = {"as_designed": scores[0], "turned": scores[1], "points": len(pts)}

    # Busbars, pads, gap, carrier ------------------------------------------

    def busbar_box(self, b, grow: float) -> tuple:
        length = busbar_length(self.cfg, b.kind)
        x, y = b.centre[:2]
        return (x - length / 2 - grow, y - self.cfg.busbar_w / 2 - grow,
                x + length / 2 + grow, y + self.cfg.busbar_w / 2 + grow)

    def run_busbars(self) -> None:
        cfg = self.cfg
        for b in self.ref.labels.busbars:
            half = (busbar_length(cfg, b.kind) / 2, cfg.busbar_w / 2)
            top = b.underside_z + cfg.busbar_t
            pair = self.faces(b.centre[:2], half, top, (-1.0, 3.0), self.band,
                             shrink=np.array([2.5, 1.0]))
            if pair is not None:
                self.busbars[b.index] = pair

    def run_pads(self) -> None:
        """Each terminal pad's top from the strips the busbar leaves exposed
        either side of it -- so the gap is measured inside one capture."""
        cfg = self.cfg
        half = (cfg.terminal_d / 2, cfg.terminal_w / 2)
        for b in self.ref.labels.busbars:
            if b.index not in self.busbars:
                continue
            cover = [self.busbar_box(b, 0.75)]
            for k, pol in b.terminals:
                t = next(t for t in self.ref.labels.terminals if t.cell_index == k and t.polarity == pol)
                pair = self.faces(t.centre[:2], half, t.top_z, (-0.75, 0.6),
                                 self.band, exclude=cover, outline=False, shrink=np.array([1.0, 0.5]))
                if pair is not None:
                    self.pads[(k, pol)] = pair

    def run_carrier(self) -> None:
        cfg = self.cfg
        cover = [self.busbar_box(b, 2.0) for b in self.ref.labels.busbars]
        half = (cfg.carrier_l / 2, cfg.carrier_w / 2)
        pair = self.faces((0.0, 0.0), half, cfg.z_carrier_top, (-0.6, 6.0),
                         self.band, exclude=cover, outline=False, shrink=np.array([5.0, 5.0]))
        self.carrier = pair

    # Weld seams -------------------------------------------------------------

    def run_seams(self) -> None:
        for i, s in enumerate(self.ref.labels.seams):
            bus = self.busbars.get(s.busbar_index)
            if bus is None or bus.scan is None:
                continue
            g = measure_seam(self.gold_cloud, s, bus.gold.plane, bus.gold.rect, np.eye(2), np.zeros(2),
                             self.cfg, self.p)
            if g is None:
                continue
            r, t = _rect_motion(bus.gold.rect, bus.scan.rect)
            m = measure_seam(self.scan_cloud, s, bus.scan.plane, bus.scan.rect, r, t, self.cfg, self.p)
            if m is not None:
                m["lumps"] += end_lumps(m, g, self.p["seam"])
                del m["ends"]
            del g["ends"]
            self.seams[i] = Pair(m, g, g["n"])


def _in_rect(xy: np.ndarray, rect: Rect, grow: float = 0.0) -> np.ndarray:
    c, s = np.cos(np.radians(rect.yaw_deg)), np.sin(np.radians(rect.yaw_deg))
    d = xy - [rect.cx, rect.cy]
    return (np.abs(d @ [c, s]) <= rect.ex / 2 + grow) & (np.abs(d @ [-s, c]) <= rect.ey / 2 + grow)


def _gap(bus_s: Plane, bus_g: Plane, pad_s: Plane, pad_g: Plane, x: float, y: float, cfg: Config) -> float:
    """Busbar underside to pad top at (x, y), scan minus golden. The underside
    is the fitted top less the busbar's design thickness."""
    gs = (bus_s.z(x, y) - cfg.busbar_t) - pad_s.z(x, y)
    gg = (bus_g.z(x, y) - cfg.busbar_t) - pad_g.z(x, y)
    return float(gs - gg)


def _rect_motion(gold: Rect, scan: Rect) -> tuple[np.ndarray, np.ndarray]:
    """The 2D rigid motion taking the golden outline onto the scanned one."""
    th = np.radians(scan.yaw_deg - gold.yaw_deg)
    r = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    return r, np.array([scan.cx, scan.cy]) - r @ np.array([gold.cx, gold.cy])


def measure_seam(cloud: Cloud, seam, plane: Plane, outline: Rect, r: np.ndarray, t: np.ndarray,
                 cfg: Config, p: dict):
    """The bead along one stitch, as heights off the busbar's fitted plane.

    The stitch frame (s along, t across) is the nominal one carried by the
    busbar's measured motion (r, t), since a weld is laid where the busbar
    is. Sampled in bins of `bin` along s; per bin: whether the surface was
    melted (|h| > bead_min_h), the bead's cross-section, centre and width
    across, and the height of its crown. Returned as arrays plus whole-seam
    numbers.

    Every number is an integral over the bead, not a count of samples or the
    place of its outermost one, so none moves in steps of the sample spacing
    (fixlist F17):
    - centre: the centroid of the cross-section;
    - crown: the height along the centreline, the middle `crown_strip` of the
      bead. The median over the whole width read an arch at 84 % of its height;
    - width: cross-section over crown, the width of the box of equal height;
    - length: the centreline height summed along the longest melted run, over
      the crown: the length of a bead of full height with the same area.

    Only points on the busbar count (inside its measured `outline`): at an end
    terminal the strip would otherwise run off the busbar's end onto the pad
    1.5 mm below. "Melted" means changed near the surface, |h| above
    `bead_min_h` but not more than half the busbar thickness down; deeper
    than that, inside the stitch, is a hole."""
    q = p["seam"]
    a0, b0 = np.array(seam.start[:2]), np.array(seam.end[:2])
    c = r @ ((a0 + b0) / 2) + t
    u = r @ ((b0 - a0) / np.linalg.norm(b0 - a0))
    v = np.array([-u[1], u[0]])
    length = float(np.linalg.norm(b0 - a0))
    reach = length / 2 + q["along_margin"]
    ext = np.abs(u) * reach + np.abs(v) * q["across"]
    z = plane.z(c[0], c[1])
    pts, _ = cloud.box((c[0] - ext[0], c[1] - ext[1], z - 2.5), (c[0] + ext[0], c[1] + ext[1], z + 1.5))
    if len(pts) < p["fit"]["min_points"]:
        return None
    d = pts[:, :2] - c
    s, w = d @ u, d @ v
    inside = (np.abs(s) <= reach) & (np.abs(w) <= q["across"]) & _in_rect(pts[:, :2], outline, -0.3)
    s, w, pts = s[inside], w[inside], pts[inside]
    if len(pts) < p["fit"]["min_points"]:
        return None
    h = plane.residual(pts)
    floor = -cfg.busbar_t / 2
    melted = (np.abs(h) > q["bead_min_h"]) & (h > floor)
    edges = np.arange(-reach, reach + q["bin"], q["bin"])
    nb = len(edges) - 1
    which = np.clip(np.digitize(s, edges) - 1, 0, nb - 1)
    has = np.zeros(nb, bool)
    centre = np.full(nb, np.nan)
    width = np.full(nb, np.nan)
    crown = np.full(nb, np.nan)
    area = np.full(nb, np.nan)
    grid = np.arange(-q["across"], q["across"] + 1e-9, 0.02)
    ridge = np.zeros(nb)                    # height along the centreline, melted or not
    toe_h, steps = [], []
    for b in np.unique(which[melted]):
        sel = melted & (which == b)
        if sel.sum() < 3:
            continue
        has[b] = True
        # Cross-section on a fixed grid across, missing returns interpolated
        # over: the flanks, where grazing returns drop out, carry little of it.
        # Only where it stands off the busbar: noise beyond the bead would pull
        # the centroid toward the middle of the strip.
        allb = (which == b) & (h > floor)
        o = np.argsort(w[allb])
        sect = np.interp(grid, w[allb][o], h[allb][o], left=0.0, right=0.0)
        steps.append(np.percentile(np.diff(w[allb][o]), 98))
        sect[np.abs(sect) <= q["bead_min_h"]] = 0.0
        lump = np.abs(sect)
        if not lump.any():
            lump[np.argmin(np.abs(grid - np.median(w[sel])))] = 1.0
        centre[b] = float((lump * grid).sum() / lump.sum())
        area[b] = float(np.abs(sect).sum() * 0.02)
        off = np.abs(w - centre[b])
        top = allb & (off <= q["crown_strip"] / 2)
        crown[b] = float(np.mean(h[top])) if top.any() else float(np.interp(centre[b], grid, sect))
        ridge[b] = crown[b]
        # The toe: a band just outside the design melt width, either side of
        # where this bin's bead actually is. weld.py cuts undercut there.
        band = (which == b) & (off >= seam.width / 2 + 0.03) & (off <= seam.width / 2 + 0.3) & (h > floor)
        toe_h.append(h[band])
    mids = (edges[:-1] + edges[1:]) / 2
    nominal = np.abs(mids) <= length / 2
    height = float(np.nanmedian(crown[has])) if has.any() else 0.0
    if abs(height) > 1e-6:
        width[has] = area[has] / abs(height)
    run = _longest_run(has)
    if run.stop > run.start:
        # The bead ends somewhere inside the next bin at either end, perhaps with
        # too few points on it to count as melted.
        for b, end in ((run.start - 1, run.start), (run.stop, run.stop - 1)):
            top = (which == b) & (h > floor) & (np.abs(w - centre[end]) <= q["crown_strip"] / 2)
            if 0 <= b < nb and top.any():
                ridge[b] = float(np.mean(h[top]))
        run = slice(max(run.start - 1, 0), min(run.stop + 1, nb))
    solid = float(np.clip(ridge[run] / height, 0.0, None).sum() * q["bin"]) if abs(height) > 1e-6 else 0.0
    lumps = bead_lumps(s, w, h, mids, has, centre, crown, height, steps, q)
    for lump in lumps:
        spot = pts[lump.pop("rows")]
        lump["lo"], lump["hi"], lump["at"] = spot.min(axis=0).tolist(), spot.max(axis=0).tolist(), spot
    span = np.abs(s) <= length / 2
    toe = np.concatenate(toe_h) if toe_h else np.zeros(0)
    return {
        "n": int(len(pts)),
        "mids": mids, "has": has, "centre": centre, "width": width, "crown": crown, "area": area,
        "coverage": float(has[nominal].mean()) if nominal.any() else 0.0,
        "across_step": float(np.median(steps)) if steps else float("inf"),
        "length": solid, "height_med": height,
        "lumps": lumps,
        # The points about its two ends, for `end_lumps`, which needs the golden bead's too.
        "ends": tuple(a[np.abs(s) >= length / 2 - 3 * q["end_margin"]] for a in (s, w, h, pts)),
        "undercut": float(-np.percentile(toe, 2)) if len(toe) > 20 else 0.0,
        "deep": int((span & (h <= floor)).sum()),
        "nominal_length": length,
        "centre_xy": c.tolist(), "z": float(z),
        "u": u.tolist(), "v": v.tolist(),
    }


def _running_median(v: np.ndarray, n: int) -> np.ndarray:
    """Median over n neighbours, fewer at the ends; NaNs ignored."""
    half = n // 2
    padded = np.pad(np.asarray(v, float), half, constant_values=np.nan)
    with np.errstate(all="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)      # a window of NaNs is NaN, as it should be
        return np.nanmedian(np.lib.stride_tricks.sliding_window_view(padded, n), axis=1)


def bead_lumps(s, w, h, mids, has, centre, crown, height, steps, q: dict) -> list[dict]:
    """Drops on a bead or beside its toes: small raised spots, judged against the
    bead itself rather than against the golden one (fixlist F20).

    A bead in tolerance may still be 0.1 mm higher, 20 % wider or bowed 0.1 mm, so
    whatever differs from the golden bead there is put down to its shape, and a
    0.3 mm drop on its flank went with it. But a bead's shape runs along it and a
    drop does not. So: follow the bead's own centreline and crown, take the median
    cross-section over its length, and look for what stands above that in one
    place. The noise is measured the same way, per distance from the centreline,
    since a sloping, dim flank is several times noisier than the crown.

    The last `end_margin` at each end is left out: there the shape does change
    along the bead, and `end_lumps` looks.
    """
    run = _longest_run(has)
    if run.stop - run.start < q["lump_path_bins"] or height < q["bead_min_h"]:
        return []
    at = mids[run]
    path = np.interp(s, at, _running_median(centre[run], q["lump_path_bins"]))
    rise = np.interp(s, at, _running_median(crown[run], q["lump_path_bins"])) / height
    off = w - path
    on = (s >= at[0] + q["end_margin"]) & (s <= at[-1] - q["end_margin"]) & (np.abs(off) <= q["lump_reach"])
    if on.sum() < 100:
        return []
    s, off, z, rise = s[on], off[on], h[on], rise[on]
    # Median cross-section and its noise, in strips one sample wide.
    step = max(float(np.median(steps)), 0.03)
    n = int(np.ceil(2 * q["lump_reach"] / step))
    strip = np.clip(((off + q["lump_reach"]) / (2 * q["lump_reach"]) * n).astype(int), 0, n - 1)
    mid, shape = np.full(n, np.nan), np.full(n, np.nan)
    for k in np.unique(strip):
        mine = strip == k
        if mine.sum() >= 10:
            mid[k], shape[k] = np.median(off[mine]), np.median(z[mine] / np.maximum(rise[mine], 0.2))
    good = np.isfinite(shape)
    if good.sum() < 5:
        return []
    over = z - rise * np.interp(off, mid[good], shape[good])
    sigma = np.full(n, np.nan)
    for k in np.flatnonzero(good):
        mine = over[strip == k]
        sigma[k] = 1.4826 * np.median(np.abs(mine - np.median(mine)))
    sigma = np.interp(off, mid[good], sigma[good])
    weak = np.flatnonzero(over > np.maximum(q["lump_grow"] * sigma, q["lump_min_h"]))
    strong = over > np.maximum(q["lump_sigma"] * sigma, q["lump_min_h"])
    # The coarser way the scan samples: across, or along from the area per point.
    # (Not from the gaps in sorted s: the scanner's 1 degree turn fills them in.)
    per_point = 2 * q["lump_reach"] * (at[-1] - at[0] - 2 * q["end_margin"]) / len(s)      # mm^2
    fine = max(float(np.median(steps)), 1e-3)
    pitch = max(fine, per_point / fine)
    return [{"rows": (rows := np.flatnonzero(on)[idx]), "s": float(s[idx].mean()), "w": float(w[rows].mean()),
             "height": float(over[idx].max()), "points": int(len(idx)), "area": float(len(idx) * per_point),
             "over": over[idx]}
            for idx in _spots(s, off, weak, strong, per_point, pitch, q)]


def _spots(s, off, weak, strong, per_point: float, pitch: float, q: dict) -> list[np.ndarray]:
    """The points `weak` in groups the size and shape of a drop: spots within a
    sample and a half of each other, with at least two `strong` ones."""
    if len(weak) < q["lump_points"]:
        return []
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import cKDTree

    pairs = cKDTree(np.column_stack([s[weak], off[weak]])).query_pairs(1.5 * pitch, output_type="ndarray")
    n_groups, label = connected_components(
        coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(weak), len(weak))), directed=False)
    out = []
    for g in range(n_groups):
        idx = weak[label == g]
        if len(idx) < q["lump_points"] or strong[idx].sum() < 2 or len(idx) * per_point < q["lump_min_area"]:
            continue
        size = np.array([np.ptp(s[idx]), np.ptp(off[idx])]) + pitch
        if size.max() > q["lump_max_size"] or size.max() > 3 * size.min():
            continue                                 # a ridge along the bead is its shape, not a drop
        out.append(idx)
    return out


def end_lumps(scan: dict, gold: dict, q: dict) -> list[dict]:
    """Drops on or beside a bead's two ends, where `bead_lumps` can't look: its
    shape changes along itself there (a round start, a crater at the stop).

    The golden bead has the same ends. So: lay the golden end over the scan's,
    carried by this bead's own path, width and crown as read further in, slide it
    to where this bead really ends, and look for what stands above it. A bead may
    end a millimetre early and still be in tolerance, so where it ends is fitted
    too, by the least mean |difference| with each capped at `end_cap`: a drop is a
    small part of the end and can't pull it far. (By how long the bead reads it
    could not be done: a drop on the end reads as more bead.)

    8 of the 8 drops missed on or beside welds up to 31 Dec 2026 lay within 1 mm
    of an end, and none further in (fixlist F30)."""
    from scipy.ndimage import map_coordinates
    from scipy.spatial import cKDTree

    bin_ = q["bin"]
    a, b = _longest_run(scan["has"]), _longest_run(gold["has"])
    if min(a.stop - a.start, b.stop - b.start) < 2 * q["lump_path_bins"] or \
            min(scan["height_med"], gold["height_med"]) < q["bead_min_h"]:
        return []
    rise = scan["height_med"] / gold["height_med"]
    wide = float(np.nanmedian(scan["width"][a]) / np.nanmedian(gold["width"][b]))
    cell, reach, back = 0.04, q["lump_reach"], q["end_margin"] + 0.5       # mm: of the end's height map; how far
    out = []                                                              # to either side, and into the bead, it goes
    skip = int(np.ceil(q["end_margin"] / bin_))
    for side in (-1.0, 1.0):
        # d: along the bead, out of this end. The golden end's heights on a fine grid (d, across).
        d0 = max(side * gold["mids"][b.start], side * gold["mids"][b.stop - 1]) + bin_ / 2
        gs, gw, gh, _ = gold["ends"]
        near = side * gs > 0
        gd, gw, gh = side * gs[near] - d0, gw[near] - np.nanmedian(gold["centre"][b]), gh[near]
        dd, ww = np.arange(-back - 0.7, 1.6, cell), np.arange(-reach - 0.4, reach + 0.4, cell)
        if len(gd) < 200:
            continue
        far, idx = cKDTree(np.column_stack([gd, gw])).query(np.stack(np.meshgrid(dd, ww, indexing="ij"), -1), k=4)
        weight = 1.0 / np.maximum(far, 1e-3) ** 2
        end = (gh[idx] * weight).sum(-1) / weight.sum(-1)
        slope = np.hypot(*np.gradient(end, cell))
        # This bead's own path near this end: a line through its last bins further in.
        inner = np.arange(a.start + skip, a.stop - skip)
        inner = inner[np.argsort(-side * scan["mids"][inner])][:q["lump_path_bins"] + 1]
        ok = np.isfinite(scan["centre"][inner])
        if ok.sum() < 4:
            continue
        tilt, at = np.polyfit(side * scan["mids"][inner][ok] - d0, scan["centre"][inner][ok], 1)
        s, w, h, pts = scan["ends"]
        d = side * s - d0
        mine = np.flatnonzero((d > -back - 1.5) & (d < 1.2) & (np.abs(w - at - tilt * d) < reach + 0.3))
        if len(mine) < 200:
            continue
        d, off, z = d[mine], w[mine] - at - tilt * d[mine], h[mine]

        def laid(e, c, what=end, at=slice(None)):
            """The golden end's `what` under each point, for a bead ending at `e`, `c` off its path."""
            return map_coordinates(what, [((d[at] - e) / wide - dd[0]) / cell, ((off[at] - c) / wide - ww[0]) / cell],
                                   order=1, mode="nearest")

        few = slice(None, None, max(len(d) // 600, 1))                      # enough to slide it by

        def misfit(x):
            here = d[few] > x[0] - back
            return np.minimum(np.abs(z[few] - rise * laid(*x, at=few))[here], q["end_cap"]).mean()

        best = (0.0, 0.0)
        for step, n, m in ((0.1, 14, 0), (0.04, 3, 2), (0.015, 2, 2)):
            best = min(((best[0] + i * step, best[1] + j * step) for i in range(-n, n + 1) for j in range(-m, m + 1)), key=misfit)
        over, steep = z - rise * laid(*best), laid(*best, slope)
        level = over[steep < 0.05]
        flat = 1.4826 * np.median(np.abs(level if len(level) > 50 else over))
        # On a slope the height is off by as much as the point is sideways, and a sloping, dim surface
        # is noisier: 0.05 mm in the fixed scanner's view of a crater, 0.01 on the flat.
        sloping = steep > 0.15
        aside = 1.4826 * np.median(np.abs(over[sloping]) / steep[sloping]) if sloping.sum() > 50 else 0.0
        sigma = np.hypot(flat, steep * max(aside, q["end_slip"]))
        zone = (d > best[0] - back) & (d < best[0] + 1.0) & (np.abs(off - best[1]) < reach)
        weak = np.flatnonzero(zone & (over > np.maximum(q["lump_grow"] * sigma, q["lump_min_h"])))
        strong = over > np.maximum(q["lump_sigma"] * sigma, q["end_min_h"])
        per_point = 2 * reach * (back + 1.0) / max(zone.sum(), 1)
        fine = max(scan["across_step"], 1e-3)
        for idx in _spots(d, off, weak, strong, per_point, max(fine, per_point / fine), q):
            spot = pts[mine[idx]]
            out.append({"s": float(side * (d[idx].mean() + d0)), "w": float(w[mine[idx]].mean()), "height": float(over[idx].max()),
                        "points": int(len(idx)), "area": float(len(idx) * per_point),
                        "lo": spot.min(axis=0).tolist(), "hi": spot.max(axis=0).tolist(),
                        "at": spot, "over": over[idx]})
    return out


def _longest_run(flags: np.ndarray) -> slice:
    """The longest unbroken run of True."""
    best, start = slice(0, 0), None
    for i, flag in enumerate([*flags, False]):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            if i - start > best.stop - best.start:
                best = slice(start, i)
            start = None
    return best


# -- residual segmentation ---------------------------------------------------------

@dataclass
class Region:
    kind: str                # "raised" or "missing"
    n: int
    area: float              # mm^2
    peak: float              # mm, largest |r| (nan where only missing data)
    material: str            # what the golden capture says the surface should be
    missing_fraction: float  # of the region's rays, how many returned nothing
    location: tuple
    bounds: tuple
    scan_idx: np.ndarray = field(repr=False, default=None)
    gold_pts: np.ndarray = field(repr=False, default=None)
    on_step: float = 0.0     # fraction of its rays near a discontinuity of the golden capture
    # A completed region (fixlist F8): the strict core it grew from, which
    # classification's fraction tests also judge.
    core_scan_idx: np.ndarray = field(repr=False, default=None)
    core_gold_pts: np.ndarray = field(repr=False, default=None)
    proud: bool = False      # stands above both faces of the edge it sits on (`stands_proud`, F21), or
                             # clear of its foot (F31): not the edge, wherever a moved part put that


def step_band(gold: Golden, grid: tuple, misreg: float, q: dict):
    """Rays (on the sensor grid) within reach of a discontinuity of the golden
    capture: a depth step between neighbouring rays along the measuring
    direction larger than step_slope x spacing + step_min (a surface tilted
    up to ~72 deg changes by less), or a shadow / silhouette boundary (one
    neighbour returned a point, the other did not). Widened by
    1 + ceil(misreg / spacing) rays: a capture registered to within `misreg`
    moves every such edge by up to that much, in any view, and the residual
    there is misregistration, not a defect. The outline band is the special
    case of this for parts detection measured."""
    from scipy import ndimage

    rows, cols = grid
    present = np.zeros(rows * cols, bool)
    present[gold.index] = True
    depth = np.full(rows * cols, np.nan)
    depth[gold.index] = (gold.points * gold.axis).sum(axis=1)
    present, depth = present.reshape(rows, cols), depth.reshape(rows, cols)
    thr = q["step_slope"] * gold.spacing + q["step_min"]
    edge = np.zeros((rows, cols), bool)
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, rows - dr), slice(max(0, -dc), cols - max(0, dc)))
        b = (slice(dr, rows), slice(max(0, dc), cols - max(0, -dc) if dc < 0 else cols))
        pa, pb = present[a], present[b]
        jump = (pa != pb) | (pa & pb & (np.abs(depth[a] - depth[b]) > thr))
        edge[a] |= jump & pa
        edge[b] |= jump & pb
    k = 1 + int(np.ceil(misreg / max(gold.spacing, 1e-6)))
    return ndimage.binary_dilation(edge, np.ones((3, 3), bool), iterations=k).ravel()


def noise_vs_signal(r: np.ndarray, s: np.ndarray, per_bin: int) -> np.ndarray | None:
    """Each ray's noise sigma from its returned signal, fitted to the capture
    itself: sigma^2 = a^2 + b^2 / s, a floor plus shot noise (variance
    inversely proportional to the light returned). The rays are cut into bins
    of `per_bin` in order of signal; each bin's robust sigma (1.4826 MAD) is a
    sample, and a, b come from a non-negative least squares fit weighted to
    relative error. Robust bins mean a defect's few rays do not move the fit.
    None if there are too few bins to fit."""
    from scipy.optimize import nnls

    s = np.maximum(s, 1e-3)
    order = np.argsort(s, kind="stable")
    n_bins = len(order) // per_bin
    if n_bins < 3:
        return None
    rows, target = [], []
    for chunk in np.array_split(order, n_bins):
        rc = r[chunk]
        sig = 1.4826 * float(np.median(np.abs(rc - np.median(rc))))
        if sig <= 0:
            continue
        rows.append([1.0, float(np.mean(1.0 / s[chunk]))])
        target.append(sig ** 2)
    if len(rows) < 3:
        return None
    a_mat, t = np.asarray(rows), np.asarray(target)
    (a2, b2), _ = nnls(a_mat / t[:, None], np.ones(len(t)))
    return np.sqrt(a2 + b2 / s)


def sideways_gain(gold: Golden, grid: tuple, rays: np.ndarray, cap: float = 20.0) -> np.ndarray:
    """|n_h| / |n . a| for golden rays `rays` (indices into gold's arrays): how
    much a sideways shift of the surface under each ray changes the depth it
    reads. The normals come from the golden points of the neighbouring grid
    cells, one per quadrant (right/left x down/up), and the steepest counts: a
    ray at a crease (a wall's foot) lands on either face once the part moves,
    and averaging the two halved the bound there. A ray with no quadrant whole
    gets 0, leaving the other bounds. Capped where the ray grazes the surface
    (n . a -> 0)."""
    rows, cols = grid
    idx = gold.index
    order = None
    if len(idx) > 1 and np.any(np.diff(idx) <= 0):
        order = np.argsort(idx, kind="stable")
        idx = idx[order]
    cell = gold.index[rays]
    r0, c0 = cell // cols, cell % cols

    def neighbour(dr, dc):
        rr, cc = r0 + dr, c0 + dc
        inside = (rr >= 0) & (rr < rows) & (cc >= 0) & (cc < cols)
        want = np.where(inside, rr * cols + cc, -1)
        k = np.clip(np.searchsorted(idx, want), 0, len(idx) - 1)
        hit = inside & (idx[k] == want)
        if order is not None:
            k = order[k]
        return np.where(hit, k, -1)

    here = gold.points[rays]
    axis = gold.axis[rays]
    gain = np.zeros(len(rays))
    side = {}
    for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        k = neighbour(dr, dc)
        side[dr, dc] = ((gold.points[np.where(k >= 0, k, rays)] - here) * (dr + dc), k >= 0)
    for su in ((0, 1), (0, -1)):
        for sv in ((1, 0), (-1, 0)):
            (tu, ok_u), (tv, ok_v) = side[su], side[sv]
            n = np.cross(tu, tv)
            norm = np.linalg.norm(n, axis=1)
            ok = ok_u & ok_v & (norm > 0)
            n = n / np.where(ok, norm, 1.0)[:, None]
            facing = np.abs((n * axis).sum(axis=1))
            g = np.hypot(n[:, 0], n[:, 1]) / np.maximum(facing, 1.0 / cap)
            gain = np.maximum(gain, np.where(ok, g, 0.0))
    return gain


def stands_proud(scan: np.ndarray, axis: np.ndarray, gold: np.ndarray, reach: float) -> tuple[np.ndarray, float]:
    """How far each scan point stands above the highest golden surface within
    `reach` of its ray, and how far the group's highest point stands above the
    highest face near any of them (mm, toward the sensor).

    What tells a drop on an edge from the edge itself (fixlist F21). Move an edge
    sideways, or let a ray graze it, and a point lands on one face or the other or
    between them: never above the higher one. A drop there does stand above it.
    The ray's own golden point cannot tell them apart: beyond a busbar's edge it is
    the surface 1.5 mm down, so a 0.3 mm drop read 1.8 mm tall over 0.1 mm^2 and
    was thrown out as too deep for its size."""
    d = gold[None] - scan[:, None]
    up = np.einsum("ijk,ik->ij", d, axis)                       # scan above gold, along each ray
    aside = np.sqrt(np.maximum(np.einsum("ijk,ijk->ij", d, d) - up ** 2, 0.0))
    near = aside <= reach
    rise = np.where(near, up, np.inf).min(axis=1)
    rise[~np.isfinite(rise)] = -np.inf                          # nothing golden near: no evidence
    face = near.any(axis=0)
    top = float(up[:, face].min(axis=1).max()) if face.any() else -np.inf
    return rise, top


def residuals(cap: Capture, gold: Golden, p: dict, regions: bool = True,
              misreg: float | None = None) -> tuple[list[Region], dict]:
    """Ray-by-ray residual against the golden capture and its connected
    regions on the sensor's own grid.

    r = (golden - scan) . axis, positive where the surface came back nearer
    the sensor than designed (something raised or added). Noise is estimated
    robustly per nominal material, sigma_m = 1.4826 MAD, so bright copper and
    matte plastic each get their own threshold."""
    from scipy import ndimage

    q = p["residual"]
    common, si, gi = np.intersect1d(cap.index, gold.index, assume_unique=True, return_indices=True)
    r = ((gold.points[gi] - cap.points[si]) * gold.axis[gi]).sum(axis=1)
    mat = gold.material[gi]
    tau = np.zeros(len(r))
    sd = np.zeros(len(r))           # per-ray noise sigma (material-wide, raised by the signal fit)
    sigma = {}
    signal = np.asarray(cap.signal, float)[si] if cap.signal is not None else None
    for m in np.unique(mat):
        sel = mat == m
        mad = float(np.median(np.abs(r[sel] - np.median(r[sel]))))
        sigma[gold.material_names[m]] = 1.4826 * mad
        tau[sel] = max(q["k_sigma"] * 1.4826 * mad, q["floor"])
        sd[sel] = 1.4826 * mad
        # Noise is not one number per material: a dim return is noisier than a
        # bright one (shot noise), and polished aluminium seen away from its
        # mirror angle returns little. One snapshot's cap rays ran from 0.028 mm
        # (bright) to 0.073 mm (signal < 0.1) against a material-wide 0.033, so
        # 5 sigma was ~2 sigma on the dim patches and noise alone made 6-ray
        # regions: 7 arm false alarms in ~300 modules (13 Nov 2026). Only ever
        # raises the threshold, where the data say the rays are noisier.
        if signal is not None and sel.sum() >= 4 * q["noise_bin_rays"]:
            s_dep = noise_vs_signal(r[sel], signal[sel], q["noise_bin_rays"])
            if s_dep is not None:
                tau[sel] = np.maximum(tau[sel], q["k_sigma"] * s_dep)
                sd[sel] = np.maximum(sd[sel], s_dep)
    noise = float(1.4826 * np.median(np.abs(r - np.median(r)))) if len(r) else 0.0
    if not regions:
        return [], {"rays_compared": int(len(r)), "noise_mm": noise, "sigma_by_material_mm": sigma}
    # The weak threshold (region growing, below): k_grow sigma, but never under
    # the floor or the misregistration allowances, which are bounds, not noise.
    weak = np.maximum(q["k_grow"] * sd, q["floor"])
    if misreg is not None:
        # X, Y and yaw come from the housing datum, good to about `misreg`; Z, roll
        # and pitch each capture registers from its own housing. A ray measuring
        # along a horizontal direction reads that X/Y error in full, so it cannot be
        # held to its noise alone. Side-on wall sweeps read the whole wall 7-13 um
        # off against a 5 um threshold: 3,592 false regions (12 Nov 2026). Looking
        # straight down this adds nothing.
        horiz = np.hypot(gold.axis[gi, 0], gold.axis[gi, 1]).astype(float)
        tau = np.maximum(tau, misreg * horiz)
        weak = np.maximum(weak, misreg * horiz)
        # The general form: a surface moved sideways by d reads d |n_h| / |n . a|
        # along the ray (n its normal). Zero on a level top, the term above on a
        # wall seen side-on, and several times d on a wall seen nearly edge-on from
        # above: a close-up snapshot read a cell cap's 2 mm recess walls ~0.08 mm
        # off from a 0.027 mm residual shift, 2 false regions (12 Nov 2026). Only
        # rays already over threshold need it. (Rays over the weak threshold are a
        # superset; raising tau on rays under it changes nothing.)
        cand = np.flatnonzero(np.abs(r) > np.minimum(tau, weak))
        if len(cand):
            side = misreg * sideways_gain(gold, cap.grid, gi[cand])
            tau[cand] = np.maximum(tau[cand], side)
            weak[cand] = np.maximum(weak[cand], side)
    weak = np.minimum(weak, tau)

    rows, cols = cap.grid
    raised = np.zeros(rows * cols, bool)
    missing = np.zeros(rows * cols, bool)
    raised[common[r > tau]] = True
    missing[common[r < -tau]] = True
    lost = np.setdiff1d(gold.index, cap.index, assume_unique=True)
    missing[lost] = True
    raised_w = np.zeros(rows * cols, bool)
    missing_w = np.zeros(rows * cols, bool)
    raised_w[common[r > weak]] = True
    missing_w[common[r < -weak]] = True
    missing_w[lost] = True

    # Per grid cell, where the evidence lives.
    gold_at = np.full(rows * cols, -1, np.int64)
    gold_at[gold.index] = np.arange(len(gold.index))
    scan_at = np.full(rows * cols, -1, np.int64)
    scan_at[cap.index] = np.arange(len(cap.index))
    r_at = np.full(rows * cols, np.nan)
    r_at[common] = r
    sd_at = np.zeros(rows * cols)
    sd_at[common] = sd

    band = step_band(gold, cap.grid, misreg, q) if misreg is not None else None
    steps = step_band(gold, cap.grid, 0.0, q) if band is not None else None
    eight = np.ones((3, 3), bool)

    def components(mask):
        lab, n = ndimage.label(mask.reshape(rows, cols), structure=eight)
        if not n:
            return []
        flat = lab.ravel()
        cells = np.flatnonzero(flat)
        ids = flat[cells]
        order = np.argsort(ids, kind="stable")
        cells, ids = cells[order], ids[order]
        return np.split(cells, np.flatnonzero(np.diff(ids)) + 1)

    def beside_edge(group) -> bool:
        """Does this small group reach within `edge_band` of an edge? What lies mostly
        there is put down to the edge (Detector._regions), unless it stands proud of it
        or clear of its foot. In mm: the arm's rays are 0.02 apart one way and 0.1 the
        other, so rays don't measure it (fixlist F30)."""
        group = group[gold_at[group] >= 0]
        if len(group) < q["grow_strong_min"]:
            return False
        pts = gold.points[gold_at[group]]
        side = np.abs(gold.axis[gold_at[group[0]]]) <= 0.5
        if np.ptp(pts[:, side], axis=0).max() > q["edge_max_size"]:
            return False
        fine = float(np.median(gold.footprint[gold_at[group]])) / gold.spacing
        k = int(np.ceil(q["edge_band"] / max(min(gold.spacing, fine), 1e-3))) + 1
        rr, cc = group // cols, group % cols
        box = (np.arange(max(rr.min() - k, 0), min(rr.max() + k + 1, rows))[:, None] * cols +
               np.arange(max(cc.min() - k, 0), min(cc.max() + k + 1, cols))).ravel()
        box = box[steps[box] & (gold_at[box] >= 0)]
        if not len(box):
            return False
        away = np.linalg.norm(pts[:, None, side] - gold.points[gold_at[box]][None][:, :, side], axis=2).min(axis=1)
        return bool(np.mean(away <= q["edge_band"]) > 0.1)

    def proud_region(group):
        """The drop or particle these raised rays on an edge belong to (F21), with
        its grid cells, or None: every ray round them that stands above both faces.
        Not only the rays over threshold: next to an edge that allows for the edge
        itself moving, and splits a drop on it in two."""
        group = group[gold_at[group] >= 0]
        if len(group) < q["grow_strong_min"]:
            return None
        axis = gold.axis[gold_at[group[0]]].astype(float)
        side = np.abs(axis) <= 0.5                              # the directions across the view
        span = gold.points[gold_at[group]][:, side]
        if np.ptp(span, axis=0).max() > q["edge_max_size"]:
            return None
        # The higher face is at most a diagonal step between rays away, plus how far
        # the capture may be out of place. One spacing was not enough: in a close-up
        # snapshot (0.29 mm) seven rays on a cap's top, along its edge, found only
        # the foam below and read as debris 6 mm tall (30 Dec 2026).
        reach = max(q["edge_band"], np.sqrt(2) * gold.spacing + misreg)
        lo, hi = span.min(axis=0) - 3 * reach, span.max(axis=0) + 3 * reach
        # The rays round the group, out to 3 x reach: by its finest pitch, then trimmed to mm.
        fine = float(np.median(gold.footprint[gold_at[group]])) / gold.spacing
        k = int(np.ceil(3 * reach / max(min(gold.spacing, fine), 1e-3)))
        rr, cc = group // cols, group % cols
        box = (np.arange(max(rr.min() - k, 0), min(rr.max() + k + 1, rows))[:, None] * cols +
               np.arange(max(cc.min() - k, 0), min(cc.max() + k + 1, cols))).ravel()
        box = box[gold_at[box] >= 0]
        pts = gold.points[gold_at[box]]
        inside = ((pts[:, side] >= lo) & (pts[:, side] <= hi)).all(axis=1)
        box, pts = box[inside], pts[inside]
        least = np.maximum(q["k_sigma"] * sd_at, q["edge_min_rise"])[box]
        cells = box[np.nan_to_num(r_at[box], nan=-np.inf) > least]
        if len(cells) < q["min_points"]:
            return None
        rise, _ = stands_proud(cap.points[scan_at[cells]], gold.axis[gold_at[cells]].astype(float), pts, reach)
        cells = cells[rise > np.maximum(q["k_sigma"] * sd_at[cells], q["edge_min_rise"])]
        # Of those, the piece the group touches.
        patch = np.zeros((rows, cols), bool)
        patch.ravel()[cells] = True
        r0, r1, c0, c1 = max(rr.min() - k, 0), rr.max() + k + 1, max(cc.min() - k, 0), cc.max() + k + 1
        lab, _ = ndimage.label(patch[r0:r1, c0:c1], structure=eight)
        mine = lab[cells // cols - r0, cells % cols - c0]
        touched = np.unique(mine[np.isin(cells, group)])
        cells = cells[np.isin(mine, touched)]
        area = float(gold.footprint[gold_at[cells]].sum())
        if len(cells) < q["min_points"] or area < q["min_area"]:
            return None
        here, golden = cap.points[scan_at[cells]], gold.points[gold_at[cells]]
        size = np.ptp(golden[:, side], axis=0)
        if size.max() > q["edge_max_size"]:
            return None
        # A drop is about as wide as it is long; rays that changed face are a line.
        size = size + gold.spacing
        if size.max() > q["line_aspect"] * size.min() or min(len(np.unique(cells // cols)), len(np.unique(cells % cols))) < 2:
            return None
        rise, top = stands_proud(here, gold.axis[gold_at[cells]].astype(float), pts, reach)
        mats = gold.material[gold_at[cells]]
        return Region("raised", len(cells), area, top if top > q["edge_min_rise"] else float(rise.max()),
                      gold.material_names[int(np.bincount(mats).argmax())], 0.0,
                      tuple(map(float, here.mean(axis=0))),
                      (tuple(map(float, here.min(axis=0))), tuple(map(float, here.max(axis=0)))),
                      scan_at[cells], golden, float(band[cells].mean()), proud=True), cells

    def foot_region(group):
        """The drop at the foot of an edge that these raised rays belong to, or None.

        It can't stand above both faces: a busbar's top is 1.5 mm up, a drop 0.2. But
        an edge can only be off by `misreg` and one sample, and a drop reaches farther
        out than that. So: of the group, the rays with no higher golden surface within
        that reach, and below the higher face, since an edge that did move farther
        reads that face's height. A 0.21 mm drop 0.12 mm from a busbar's side, seen by
        27 of the arm's rays, was put down to the side (fixlist F31)."""
        group = group[gold_at[group] >= 0]
        if len(group) < q["min_points"]:
            return None
        axis = gold.axis[gold_at[group]].astype(float).mean(axis=0)
        axis /= np.linalg.norm(axis)
        rr, cc = group // cols, group % cols
        across = lambda p: p - (p @ axis)[..., None] * axis                # without the part along the view
        here = across(gold.points[gold_at[group]])
        if np.ptp(here, axis=0).max() > q["edge_max_size"]:
            return None

        def pitch(step, same, along):
            """Distance between neighbouring rays one way on the grid, in mm."""
            n = group[(same + along < (rows if step == cols else cols))]
            n = n[gold_at[n + step * along] >= 0] if len(n) else n
            if not len(n):
                return gold.spacing
            return float(np.median(np.linalg.norm(
                across(gold.points[gold_at[n + step * along]] - gold.points[gold_at[n]]), axis=1)))

        by_row, by_col = max(pitch(cols, rr, 1), 1e-3), max(pitch(1, cc, 1), 1e-3)

        def highest(mm):
            """The highest golden surface (toward the sensor) within `mm` and a sample of each ray."""
            a, b = 1 + int(np.ceil(mm / by_row)), 1 + int(np.ceil(mm / by_col))
            r0, c0 = max(rr.min() - a, 0), max(cc.min() - b, 0)
            r1, c1 = min(rr.max() + a + 1, rows), min(cc.max() + b + 1, cols)
            at = gold_at.reshape(rows, cols)[r0:r1, c0:c1]
            up = np.where(at >= 0, -(gold.points[at] @ axis), -np.inf)
            return ndimage.maximum_filter(up, size=(2 * a + 1, 2 * b + 1), mode="constant", cval=-np.inf)[rr - r0, cc - c0]

        level = -(gold.points[gold_at[group]] @ axis)
        rise = r_at[group]
        clear = (highest(misreg) < level + q["step_min"]) & \
            (rise > np.maximum(q["k_sigma"] * sd_at[group], q["edge_min_rise"]))
        if clear.sum() < q["min_points"]:
            return None
        if np.median((highest(q["edge_band"]) - level - rise)[clear]) < q["edge_min_rise"]:
            return None
        cells = group[clear]
        wide = np.array([np.ptp(rr[clear]) * by_row + by_row, np.ptp(cc[clear]) * by_col + by_col])
        area = float(gold.footprint[gold_at[cells]].sum())
        if area < q["min_area"] or wide.max() > q["line_aspect"] * wide.min() or \
                min(len(np.unique(rr[clear])), len(np.unique(cc[clear]))) < 2:
            return None
        there, golden = cap.points[scan_at[cells]], gold.points[gold_at[cells]]
        return Region("raised", len(cells), area, float(r_at[cells].max()),
                      gold.material_names[int(np.bincount(gold.material[gold_at[cells]]).argmax())], 0.0,
                      tuple(map(float, there.mean(axis=0))),
                      (tuple(map(float, there.min(axis=0))), tuple(map(float, there.max(axis=0)))),
                      scan_at[cells], golden, float(band[cells].mean()), proud=True), cells

    def small_drop(group):
        """A drop of which only the top came back, or None.

        Its flanks are steep and shiny and return nothing, so where a wall hides half of it,
        0.05 x 0.15 mm can be all there is: too small or too thin for the rules that keep grazed
        edges out. But its height gives it away. A ray that crossed an edge reads the face on the
        other side, to a few microns, all along the edge; a drop is as long as it is wide, and
        reads a height that no face near it has (fixlist F32)."""
        group = group[gold_at[group] >= 0]
        if len(group) < q["drop_min_points"]:
            return None
        rise = r_at[group]
        if np.median(rise) < q["drop_min_rise"] or np.median(rise) < q["drop_sigma"] * np.median(sd_at[group]):
            return None
        rr, cc = group // cols, group % cols
        if min(len(np.unique(rr)), len(np.unique(cc))) < 2:
            return None
        axis = gold.axis[gold_at[group]].astype(float).mean(axis=0)
        axis /= np.linalg.norm(axis)
        golden, there = gold.points[gold_at[group]], cap.points[scan_at[group]]
        side = np.linalg.svd(axis[None])[2][1:]                            # two directions across the view
        flat = golden @ side.T
        flat = (flat - flat.mean(axis=0)) @ np.linalg.eigh(np.cov(flat.T))[1]
        size = np.ptp(flat, axis=0) + gold.spacing
        area = float(gold.footprint[gold_at[group]].sum())
        if size.max() > q["drop_max_size"] or size.max() > q["drop_aspect"] * size.min() or area < q["drop_min_area"]:
            return None
        height = -(there @ axis)
        if np.percentile(height, 90) - np.percentile(height, 10) > 0.5 * np.median(rise):
            return None                                                    # a slope or a wall, not a top
        # No design face within reach is as high as it reads.
        k = int(np.ceil((q["edge_band"] + misreg) / max(gold.spacing, 1e-3))) + 1
        fine = int(np.ceil((q["edge_band"] + misreg) / max(float(np.median(gold.footprint[gold_at[group]])) / gold.spacing, 1e-3))) + 1
        k = max(k, fine)
        box = (np.arange(max(rr.min() - k, 0), min(rr.max() + k + 1, rows))[:, None] * cols +
               np.arange(max(cc.min() - k, 0), min(cc.max() + k + 1, cols))).ravel()
        pts = gold.points[gold_at[box[gold_at[box] >= 0]]]
        near = np.linalg.norm((pts - there.mean(axis=0)) @ side.T, axis=1) < q["edge_band"] + misreg + size.max() / 2
        if (np.abs(-(pts[near] @ axis) - np.median(height)) < q["drop_off_face"]).any():
            return None
        return Region("raised", len(group), area, float(rise.max()),
                      gold.material_names[int(np.bincount(gold.material[gold_at[group]]).argmax())], 0.0,
                      tuple(map(float, there.mean(axis=0))),
                      (tuple(map(float, there.min(axis=0))), tuple(map(float, there.max(axis=0)))),
                      scan_at[group], golden, float(band[group].mean()), proud=True), group

    def region(kind, group):
        """The region these grid cells make, or None if it fails a filter."""
        g = gold_at[group]
        sidx = scan_at[group]
        area = float(gold.footprint[g[g >= 0]].sum())
        npts = len(group)
        if npts < q["min_points"]:
            return None
        # A ray or two wide along its whole length: a ray that grazed an
        # edge onto the other side of it, not something on the part. Judged in
        # grid cells, but only for a region that is a line in mm or lies on an
        # edge: the grid is not square (fixlist F10a), and a round particle on a
        # sparse-profile sweep is a few profiles wide by many points long.
        gxy = gold.points[g[g >= 0], :2]
        if len(gxy) >= 3:
            ev = np.linalg.eigvalsh(np.cov(gxy.T))
            line = ev[1] > q["line_aspect"] ** 2 * max(ev[0], 1e-12)
        else:
            line = True
        edge = band is not None and band[group].mean() > 0.5
        graze_shaped = line or edge
        span = max(len(np.unique(group // cols)), len(np.unique(group % cols)))
        # A line in mm a ray thick is a graze however short. The length floor is
        # for regions judged only by sitting on an edge, where a short compact
        # blob may be real. Short lines escaped it: 6-7 rays along a cap / foam
        # boundary (same height, so no step edge) read as a false FOD (F10b) and a
        # false dent (F10h), 18 Nov 2026.
        if graze_shaped and (line or span >= 3 * q["min_thickness"]) and npts / span < q["min_thickness"]:
            return None
        gone = float((sidx < 0).mean())
        if area < (q["missing_min_area"] if kind == "missing" and gone > 0.5 else q["min_area"]):
            return None
        pts = [gold.points[g[g >= 0]], cap.points[sidx[sidx >= 0]]]
        pts = np.vstack([x for x in pts if len(x)])
        here = cap.points[sidx[sidx >= 0]] if kind == "raised" and (sidx >= 0).any() else gold.points[g[g >= 0]]
        if not len(here):
            return None
        mats = gold.material[g[g >= 0]]
        material = gold.material_names[int(np.bincount(mats).argmax())] if len(mats) else "none"
        rr = r_at[group]
        peak = float(np.nanmax(np.abs(rr))) if np.isfinite(rr).any() else float("nan")
        # Far deeper (or taller) than it is wide: a ray that crossed a
        # step edge onto the surface beside it, not a dent or a particle.
        # (A round region off every edge can be deeper than it is wide: a
        # particle bridging a recess reads its height plus the recess depth.)
        if graze_shaped and np.isfinite(peak) and peak > q["max_aspect"] * np.sqrt(max(area, 1e-12)):
            return None
        return Region(kind, npts, area, peak, material, gone,
                      tuple(map(float, here.mean(axis=0))),
                      (tuple(map(float, pts.min(axis=0))), tuple(map(float, pts.max(axis=0)))),
                      sidx[sidx >= 0], gold.points[g[g >= 0]],
                      float(band[group].mean()) if band is not None else 0.0)

    regions: list[Region] = []
    grown = 0
    for kind, mask, mask_w in (("raised", raised, raised_w), ("missing", missing, missing_w)):
        taken = np.zeros(rows * cols, bool)
        shaped = np.zeros(rows * cols, bool)     # strict pieces rejected for their shape, not their size
        groups = components(mask)
        if kind == "raised" and band is not None:               # drops on edges first: each claims all its rays
            for group in groups:
                if taken[group].any() or not (band[group].mean() > 0.5 or beside_edge(group)):
                    continue
                if (found := proud_region(group) or foot_region(group) or small_drop(group)) is not None:
                    regions.append(found[0])
                    taken[found[1]] = taken[group] = True
        for group in groups:
            if taken[group].any():
                continue
            reg = region(kind, group)
            if reg is None and kind == "raised" and band is not None and (small := small_drop(group)) is not None:
                reg = small[0]
            if reg is not None:
                regions.append(reg)
                taken[group] = True
            elif len(group) >= q["min_points"]:
                shaped[group] = True
        # Evidence over a small compact region (fixlist F8). A spatter drop on a
        # dim return spreads its evidence: 0.2 mm drops on copper put 2-3 rays
        # over 5 sigma and 6-8 over 3 sigma, in 3 x 3 to 2 x 5 blobs, and were
        # lost ray by ray (F7's honest noise threshold). Six rays over 3 sigma
        # among nine neighbours is ~1e-9 per capture from noise alone. So a
        # connected group of rays over the weak threshold (k_grow sigma, and
        # every misregistration allowance: those are bounds, not noise) is a
        # region if it is
        #   - small: at most grow_max_points rays (big weak areas are where a
        #     systematic offset under threshold would hide; the strict pass
        #     keeps big things),
        #   - compact: two or more rays across both ways, its box no longer than
        #     grow_aspect x its width and at least grow_fill full (a first form
        #     grew over any weak area and chained single strong rays along a
        #     foam pad's top into one-ray-wide "fod" lines: 2 false alarms in
        #     the arm regression, 13 Nov 2026),
        #   - backed by at least grow_strong_min rays over the full threshold,
        #   - off every edge (none in the step band) and fully returned,
        #   - clear of any region kept, and of any strict piece rejected for its
        #     shape (min_points or more rays), which growth must not overturn,
        # and it then passes the same filters. Regions the strict pass keeps are
        # unchanged.
        for group in components(mask_w):
            if taken[group].any() or shaped[group].any() or len(group) > q["grow_max_points"]:
                continue
            strong = group[mask[group]]
            if len(strong) < q["grow_strong_min"]:
                continue
            rr, cc = group // cols, group % cols
            h, w = int(rr.max() - rr.min()) + 1, int(cc.max() - cc.min()) + 1
            if min(h, w) < 2 or max(h, w) > q["grow_aspect"] * min(h, w) or len(group) < q["grow_fill"] * h * w:
                continue
            if not np.isfinite(r_at[group]).all() or (band is not None and band[group].any()):
                continue
            reg = region(kind, group)
            if reg is None:
                continue
            # What classification judges by fraction (near an edge, near an
            # outline, explained) it judges on the strong rays too, so weak
            # ones cannot dilute it.
            reg.core_scan_idx = scan_at[strong]
            reg.core_gold_pts = gold.points[gold_at[strong]]
            regions.append(reg)
            taken[group] = True
            grown += 1
    stats = {"rays_compared": int(len(r)), "noise_mm": noise,
             "sigma_by_material_mm": sigma, "missing_rays": int(len(lost)),
             "regions": len(regions), "regions_grown": grown}
    return regions, stats


# -- the report -----------------------------------------------------------------

@dataclass
class Finding:
    cls: str
    magnitude: float
    location: tuple
    bounds: tuple
    capture: str
    feature: str
    measured: dict = field(default_factory=dict)


@dataclass
class DefectReport:
    stage: str
    findings: list
    measurements: dict
    uncovered: dict
    captures: list
    detect_hash: str
    timings_s: dict
    # What the station tells the line: NOK if anything was found; INCOMPLETE
    # if nothing was, but some feature was never seen (that is not a pass);
    # OK otherwise.
    result: str = ""

    def by_class(self) -> dict:
        out: dict = {}
        for f in self.findings:
            out.setdefault(f.cls, []).append(f)
        return out

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(asdict(self), indent=indent, default=_jsonable)


def _jsonable(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    raise TypeError(type(o))


def _box(*pts, grow: float = 0.0) -> tuple:
    a = np.array([np.asarray(p, float) for p in pts])
    return (tuple(map(float, a.min(axis=0) - grow)), tuple(map(float, a.max(axis=0) + grow)))


def _rect_box(rect: Rect, z0: float, z1: float) -> tuple:
    c = rect.corners()
    return ((float(c[:, 0].min()), float(c[:, 1].min()), z0), (float(c[:, 0].max()), float(c[:, 1].max()), z1))


def _union(*boxes) -> tuple:
    lo = np.min([b[0] for b in boxes], axis=0)
    hi = np.max([b[1] for b in boxes], axis=0)
    return (tuple(map(float, lo)), tuple(map(float, hi)))


# -- classification -------------------------------------------------------------

class Detector:
    def __init__(self, stage: Stage, ref: Reference | None = None, params: dict | None = None,
                 align: bool = True):
        self.stage = stage
        self.ref = ref or Reference(stage)
        self.cfg = self.ref.cfg
        self.p = params or load_detect_params()
        self.do_align = align

    def run(self, captures: list[Capture]) -> DefectReport:
        """Detect over all captures. Memory: each capture is measured and then
        released (Measurer.release), and an aligned capture replaces its
        unaligned original in `captures`, so the original can be freed -- the
        caller's list holds the aligned captures afterwards."""
        timings: dict = {}
        per: list[tuple[Capture, Measurer, list[Region], dict]] = []
        cap_info = []
        # Registration first, for the whole load: Z, roll and pitch per capture
        # from its housing, and the housing strips each capture saw whole.
        # With several captures, X, Y and yaw come once from the best whole
        # view of each strip (joint_datum) -- one module, one placement.
        fits: dict = {}
        joint = None
        if self.do_align:
            for ci, cap in enumerate(captures):
                t0 = time.perf_counter()
                gold = self.ref.golden(cap)
                timings[f"{cap.name}:golden"] = time.perf_counter() - t0
                t0 = time.perf_counter()
                fits[ci] = housing_fit(cap, gold, self.ref, self.p)
                timings[f"{cap.name}:align"] = time.perf_counter() - t0
                del gold
                _trim()
            if len(captures) > 1:
                joint = joint_datum({captures[ci].name: f[1].get("strips", []) for ci, f in fits.items()
                                     if not looks_only(captures[ci])}, self.p)
        for ci in range(len(captures)):
            cap = captures[ci]
            info: dict = {"name": cap.name, "sensor": cap.sensor, "params_hash": cap.params_hash,
                          "points": int(len(cap.points)), "settings": cap.settings}
            aligned = False
            if self.do_align:
                t, info["icp"] = align(cap, None, self.ref, self.p, fit=fits[ci], joint=joint)
                # X, Y and yaw are as good as the captures they came from.
                info["icp"]["datum_spacing_mm"] = max(
                    f[1]["spacing_mm"] for cj, f in fits.items()
                    if (captures[cj].name in joint[1] if joint is not None else cj == ci))
                if not info["icp"].get("kept_fixture_pose"):
                    cap = cap.transformed(t)
                    captures[ci] = cap
                    aligned = True
            # Timed apart: the golden cast is ray tracing the clean CAD, which a
            # real cell does once per station pose (or on a GPU), not per module.
            t0 = time.perf_counter()
            gold = self.ref.golden(cap)
            timings[f"{cap.name}:golden"] = timings.get(f"{cap.name}:golden", 0.0) + time.perf_counter() - t0
            t0 = time.perf_counter()
            _, rstats = residuals(cap, gold, self.p, regions=False)
            m = Measurer(self.ref, cap, gold, self.p, rstats["noise_mm"])
            if self.stage == "pre_busbar":
                m.run_terminals()
                m.run_caps()
                m.run_polarity()
            else:
                m.run_busbars()
                m.run_pads()
                m.run_carrier()
                if self.stage == "post_weld":
                    m.run_seams()
            timings[f"{cap.name}:measure"] = time.perf_counter() - t0
            m.release()
            del gold
            if aligned:
                self.ref.forget(cap)
            _trim()
            per.append((cap, m, [], info))
            cap_info.append(info)

        findings: list[Finding] = []
        measurements: dict = {}
        uncovered: dict = {}
        # Each feature method records the correction that moves its part from
        # where it was designed to where it was measured.
        self._motions, self._bead_motions, self._shape_read = {}, {}, set()
        self._borderline: list[dict] = []
        reading = [x for x in per if not looks_only(x[0])]
        if self.stage == "pre_busbar":
            self._terminals_and_cells(reading, findings, measurements, uncovered)
        else:
            self._busbars(reading, findings, measurements, uncovered)
            self._carrier(reading, findings, measurements)
            if self.stage == "post_weld":
                self._seams(reading, findings, measurements, uncovered)

        # Residuals against the module as measured: what is left is what no
        # feature measurement accounts for.
        moved = {k: v for k, v in self._motions.items() if _moves(v, self.p)}
        beads = {k: v for k, v in self._bead_motions.items() if _moves(v, self.p)}
        scene = self.ref.as_measured_scene(moved, beads) if moved or beads else None
        for i, (cap, m, _, info) in enumerate(per):
            t0 = time.perf_counter()
            pred = self.ref.as_measured(cap, moved, beads, scene) if scene else self.ref.golden(cap)
            misreg = misregistration(info.get("icp", {}), pred.spacing, self.p["residual"]["fixture_tol"],
                                     self.p["residual"]["placed_tol"])
            regions, info["residual"] = residuals(cap, pred, self.p, misreg=misreg)
            info["residual"]["misregistration_mm"] = misreg
            del pred
            if scene is None:
                self.ref.forget(cap)
            _trim()
            info["residual"]["against"] = (f"the module as measured ({len(moved)} parts, "
                                           f"{len(beads)} beads moved)" if moved or beads else "the golden capture")
            per[i] = (cap, m, regions, info)
            timings[f"{cap.name}:residual"] = time.perf_counter() - t0
        self._regions(per, findings)
        if self.stage == "post_weld":
            self._lumps(per, findings)
        if self._borderline:
            measurements["borderline"] = self._borderline
        result = "NOK" if findings else ("INCOMPLETE" if uncovered else "OK")
        return DefectReport(self.stage, findings, measurements, uncovered, cap_info, detect_hash(),
                            {k: round(v, 2) for k, v in timings.items()}, result)

    # helpers ----------------------------------------------------------------

    def margin(self, part: str, key: str, step: float | None = None, reads: int = 1) -> float:
        """How far short of the limit `p[part][key]` a reading already rejects: what
        a reading near the limit can be off by (ISO 14253-1's guard band; fixlist F28).
        Three values for a weld: [read by a scan sampling at least `close_step` fine
        across it, read by any other, the mean of such a close scan and its repeats]."""
        m = self.p["margin"].get(part, {}).get(key, 0.0)
        if isinstance(m, (list, tuple)):
            close = step is not None and step <= self.p["margin"]["close_step"]
            m = m[2 if close and reads > 1 else 0 if close else 1]
        return float(m)

    def _over(self, value: float, part: str, key: str, capture: str, feature: str, extra: float = 0.0,
              step: float | None = None, reads: int = 1) -> bool:
        """Does this reading reject? The limit itself stays the drawing's (`extra`: what
        something already found adds to it). A reading within the margin on either side
        of the limit could be on the wrong side of it: it is listed, for a second look."""
        limit, margin = self.p[part][key] + extra, self.margin(part, key, step, reads)
        if margin and abs(abs(value) - limit) <= margin:
            self._borderline.append({"feature": feature, "part": part, "limit_name": key, "reading": float(value),
                                     "limit": float(limit), "margin": margin, "capture": capture})
        return bool(abs(value) > limit - margin)

    def _best(self, per, attr: str, key, tol: float | None = None, fine: bool = False):
        """The capture that saw feature `key` best, by golden support; with
        `tol`, only among captures that can judge a position against it; with
        `fine`, only among those that see the part and place it inside their sampling."""
        best = None
        for cap, m, _, _ in per:
            if tol is not None and not capable(m.gold, tol, self.p):
                continue
            pair = getattr(m, attr).get(key)
            if fine and pair is not None and not (pair.gold.rect.fine and _face_ok(pair.scan, pair.gold, self.p)):
                continue
            if pair is not None and (best is None or pair.support > best[1].support):
                best = (cap, pair, m)
        return best

    def _still(self, fine: bool, spacing: float) -> float:
        """A part read this far off or less may not have moved at all: half a sample where its
        sides lie along the sampling grid, far less where they cross it (`edge_rect`)."""
        return min(self.p["fit"]["edge_still"], spacing / 2) if fine else spacing / 2

    def _best_for_seam(self, per, i: int, tol: float):
        """The capture to read stitch `i` from: of those that see as much of it as
        any, the one that samples finest across the bead. Path, bow and width all
        lie across it, and a sweep whose laser line runs along the weld samples
        there at its coarse profile pitch: it read a 0.11 mm bow as 0.03 mm while
        a sweep across the same weld had it (fixlist F17)."""
        seen = []
        for cap, m, _, _ in per:
            pair = m.seams.get(i) if AGAIN not in cap.name else None
            if pair is not None and capable(m.gold, tol, self.p):
                seen.append((cap, pair, m))
        if not seen:
            return None
        whole = max(pair.gold["coverage"] for _, pair, _ in seen) - 0.05
        return min((x for x in seen if x[1].gold["coverage"] >= whole),
                   key=lambda x: (round(x[1].gold["across_step"], 2), -x[1].support))

    # pre-busbar -------------------------------------------------------------

    def _terminals_and_cells(self, per, findings, meas, uncovered):
        cfg, p = self.cfg, self.p
        tq, cq = p["terminal"], p["cell"]
        sites = {(t.cell_index, t.polarity): t for t in self.ref.labels.terminals}
        term: dict = {}
        for key, t in sites.items():
            best = self._best(per, "terminals", key)
            if best is None:
                uncovered.setdefault("terminal", []).append(f"pin {t.pin}")
                continue
            cap, pair, m = best
            term[key] = _terminal_entry(cap, pair, t, p, cfg.terminal_h)
            term[key]["capable"] = capable(m.gold, cq["pos_tol"], p)
            if not term[key]["capable"]:
                # The best view of this pad is too coarse to place it; a finer
                # capture that also saw it places it instead.
                fine = self._best(per, "terminals", key, cq["pos_tol"])
                if fine is not None and _face_ok(fine[1].scan, fine[1].gold, p):
                    term[key] = dict(_terminal_entry(fine[0], fine[1], t, p, cfg.terminal_h), capable=True)
                    pair = fine[1]
            if term[key]["seen"]:
                g = pair.gold
                self._motions[("terminal", *key)] = _plane_motion(pair.scan.plane, g.plane, g.rect.cx, g.rect.cy,
                                                                  pivot_z=cfg.z_cell_top)
        meas["terminals"] = {f"{k[0]}{k[1]}": v for k, v in term.items()}

        # Terminal height: each row's heights after removing what the whole
        # row shares (a straight line along it), then the 0.1 mm rule. The
        # line is fitted per capture, on every terminal of the row that capture
        # saw, so a height is always relative to its own capture's row: two
        # captures carry different alignment offsets and must not share a fit.
        rows: dict = {}
        for cap, m, _, _ in per:
            for side in (-1, 1):
                row = sorted((k for k, pair in m.terminals.items()
                              if k in sites and np.sign(sites[k].centre[1]) == side
                              and _face_ok(pair.scan, pair.gold, p)),
                             key=lambda k: sites[k].centre[0])
                if not row:
                    continue
                e = {k: (term[k] if term.get(k, {}).get("capture") == cap.name
                         else _terminal_entry(cap, m.terminals[k], sites[k], p, cfg.terminal_h)) for k in row}
                x = np.array([sites[k].centre[0] for k in row])
                dz = np.array([e[k]["dz"] for k in row])
                a, b, _ = fit_line(x, dz, floor=0.01)
                rows[cap.name, side] = {k: float(d - (a + b * xi)) for k, xi, d in zip(row, x, dz)}
                meas.setdefault("adjacent_dh", []).extend(
                    {"pins": (e[k1]["pin"], e[k2]["pin"]), "dh": e[k2]["dz"] - e[k1]["dz"],
                     "capture": cap.name}
                    for k1, k2 in zip(row, row[1:]))
        heights = {k: rows[e["capture"], np.sign(sites[k].centre[1])][k]
                   for k, e in term.items() if e["seen"]}
        for key, d in heights.items():
            e, t = term[key], sites[key]
            loc = (t.centre[0], t.centre[1], t.top_z)
            box = self.ref.part_box(("terminal", *key))
            tilted = self._over(e["tilt_deg"], "terminal", "tilt_tol", e["capture"], f"terminal pin {e['pin']}")
            if tilted:
                findings.append(Finding("terminal_tilt", e["tilt_deg"], loc, box, e["capture"],
                                        f"terminal pin {e['pin']}", {"tilt_deg": e["tilt_deg"], "dz": d}))
            rise = cfg.terminal_d / 2 * np.sin(np.radians(e["tilt_deg"])) if tilted else 0.0
            if self._over(d, "terminal", "height_tol", e["capture"], f"terminal pin {e['pin']}", rise):
                findings.append(Finding("terminal_height", d, loc, box, e["capture"],
                                        f"terminal pin {e['pin']}", {"dz_vs_row": d}))

        # Cells: pose from the terminal outlines seen in one capture, or in two
        # that each registered X, Y and yaw.
        registered = {cap.name: set(info.get("icp", {}).get("registered_axes", [])) for cap, _, _, info in per}
        cells = {}
        for k in range(cfg.n_cells):
            keys = [(k, "pos"), (k, "neg")]
            seen = [key for key in keys if key in term]
            if not seen:
                uncovered.setdefault("cell", []).append(k)
                continue
            cx = cfg.cell_centre_x(k)
            # Out to the side plates: a cell pushed sideways bulges them.
            box = _box((cx - cfg.cell_t / 2, -cfg.cell_w / 2 - cfg.side_plate_t, cfg.z_cell_bottom),
                       (cx + cfg.cell_t / 2, cfg.cell_w / 2 + cfg.side_plate_t, cfg.z_wall_top))
            present = [key for key in seen if term[key]["seen"]]
            placeable = [key for key in present if term[key]["capable"]]
            if not present:
                if len(seen) == 2 or self._missing_evidence(per, k):
                    findings.append(Finding("missing_cell", 1.0, (cx, 0.0, cfg.z_cell_top), box,
                                            term[seen[0]]["capture"], f"cell {k}",
                                            {"terminals_seen": 0}))
                continue
            if not placeable:
                # Seen, but only by captures too coarse to place a pad against
                # pos_tol: its position is not measured, which is not a pass.
                uncovered.setdefault("cell position", []).append(k)
                continue
            by_cap: dict = {}
            for key in placeable:
                by_cap.setdefault(term[key]["capture"], []).append(key)
            cap_name, keys_here = max(by_cap.items(), key=lambda kv: len(kv[1]))
            # Both terminals, from two captures, when each registered X, Y and yaw
            # (to the housing, so both are in the module's frame to half a
            # sample). One pad alone gives yaw only to a sample step over its
            # length -- 0.025 mm / 17.5 mm = 0.08 deg on the arm's sweeps -- and
            # that yaw, pivoted about a pad 57.5 mm from the cell's centre, moved
            # unmoved cells 0.1 mm in the module as measured: a 3.9 mm2 false
            # "dent" on a cell wrap (fixlist F9, 14 Nov 2026). Two pads 115 mm
            # apart give yaw to ~0.01 deg and no lever arm.
            if len(keys_here) == 1 and len(placeable) == 2 and \
                    all({"x", "y", "yaw"} <= registered.get(term[key]["capture"], set()) for key in placeable):
                keys_here = list(placeable)
            # From where the terminals stand, not from their tops: a tilted one carries
            # its top sideways, and its cell has not moved (fixlist F23).
            src = np.array([term[key]["gold_xy"] for key in keys_here])
            dst = np.array([np.subtract(term[key]["xy"], term[key]["lean"]) for key in keys_here])
            if len(keys_here) == 2:
                r, tr = rigid_2d(src, dst)
                dth = float(np.degrees(np.arctan2(r[1, 0], r[0, 0])))
            else:
                dth = float(term[keys_here[0]]["dyaw_deg"])
                th = np.radians(dth)
                r = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
                tr = dst[0] - r @ src[0]
            c0 = np.array([cx, 0.0])
            dx, dy = (r @ c0 + tr) - c0
            # Only a shift the capture resolves moves the cell in the module
            # as measured; moving it by sampling noise would leave a residual. Not moving
            # it leaves one too: a cell 0.045 mm toward its side plate bulges the sheet by
            # that much, 108 specks of "dirt" on a good module (fixlist F29).
            spacing = max(m.gold.spacing for c, m, _, _ in per
                          if c.name in {term[key]["capture"] for key in keys_here})
            still = self._still(all(term[key]["fine"] for key in keys_here), spacing)
            resolved = np.hypot(dx, dy) + np.radians(abs(dth)) * cfg.cell_w / 2 > still
            inplane = _planar(r, tr) if resolved else np.eye(4)
            self._motions[("cell", k)] = inplane
            for pol in ("pos", "neg"):
                ref_t = ("terminal", k, pol)
                self._motions[ref_t] = inplane @ self._motions.get(ref_t, np.eye(4))
            cells[k] = {"capture": cap_name, "dx": float(dx), "dy": float(dy), "dyaw_deg": dth,
                        "terminals": len(keys_here),
                        "captures": sorted({term[key]["capture"] for key in keys_here})}
            off = self._over(np.hypot(dx, dy), "cell", "pos_tol", cap_name, f"cell {k}")
            if self._over(dth, "cell", "yaw_tol", cap_name, f"cell {k}") or off:
                findings.append(Finding("cell_placement", float(np.hypot(dx, dy)),
                                        (cx, 0.0, cfg.z_cell_bottom), box, cap_name, f"cell {k}",
                                        cells[k]))
        meas["cells"] = cells

        # Polarity: whichever hypothesis the cap fits better.
        pol = {}
        for k in range(cfg.n_cells):
            best = max(((cap, m) for cap, m, _, _ in per if k in m.polarity),
                       key=lambda cm: cm[1].polarity[k]["points"], default=None)
            if best is None:
                continue
            cap, m = best
            sc = m.polarity[k]
            pol[k] = dict(sc, capture=cap.name)
            if sc["turned"] < sc["as_designed"]:
                cx = cfg.cell_centre_x(k)
                box = _box((cx - cfg.cell_t / 2, -cfg.cell_w / 2, cfg.z_cell_top),
                           (cx + cfg.cell_t / 2, cfg.cell_w / 2, cfg.z_terminal_top))
                findings.append(Finding("reversed_polarity", 180.0, (cx, 0.0, cfg.z_cell_top), box,
                                        cap.name, f"cell {k}", sc))
        meas["polarity"] = pol

    def _missing_evidence(self, per, k) -> bool:
        """Is the cap gone too, in some capture that should have seen it?"""
        frac = self.p["fit"]["min_fraction"]
        return any(k in m.caps and m.caps[k][0] < frac * m.caps[k][1] for _, m, _, _ in per)

    # pre-weld and post-weld ---------------------------------------------------

    def _busbars(self, per, findings, meas, uncovered):
        cfg, p = self.cfg, self.p
        bq = p["busbar"]
        out, gaps = {}, {}
        self._gap_planes = {}
        for b in self.ref.labels.busbars:
            # A sweep square to the module has a busbar's ends on its profile grid, and a busbar is a
            # whole number of profiles long: now and then both ends jump together and it reads a full
            # profile (0.1 mm) off along the travel. A turned scan does not (fixlist F25).
            best = (self._best(per, "busbars", b.index, bq["pos_tol"], fine=True)
                    or self._best(per, "busbars", b.index))
            if best is None:
                uncovered.setdefault("busbar", []).append(b.index)
                continue
            cap, pair, m = best
            s, g = pair.scan, pair.gold
            top = b.underside_z + cfg.busbar_t
            if not _face_ok(s, g, p):
                out[b.index] = {"capture": cap.name, "seen": False}
                continue
            dx, dy = s.rect.cx - g.rect.cx, s.rect.cy - g.rect.cy
            dyaw = s.rect.yaw_deg - g.rect.yaw_deg
            e = {"capture": cap.name, "seen": True, "dx": dx, "dy": dy, "dyaw_deg": dyaw,
                 "dz": float(s.plane.z(b.centre[0], b.centre[1]) - g.plane.z(b.centre[0], b.centre[1])),
                 "tilt_deg": float(np.degrees(np.arccos(np.clip(s.plane.normal @ g.plane.normal, -1, 1)))),
                 "extent": (s.rect.ex, s.rect.ey)}
            out[b.index] = e
            box = _union(_rect_box(s.rect, top - 2, top + 3), _rect_box(g.rect, top - 2, top + 3))
            loc = (b.centre[0], b.centre[1], top)
            e["pose_measured"] = capable(m.gold, bq["pos_tol"], p)
            motion = _plane_motion(s.plane, g.plane, b.centre[0], b.centre[1])
            reach = np.hypot(dx, dy) + np.radians(abs(dyaw)) * max(g.rect.ex, g.rect.ey) / 2
            if e["pose_measured"] and reach > self._still(g.rect.fine, m.gold.spacing):
                th = np.radians(dyaw)
                r2 = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
                gc, sc = np.array([g.rect.cx, g.rect.cy]), np.array([s.rect.cx, s.rect.cy])
                motion = _planar(r2, sc - r2 @ gc) @ motion
            self._motions[("busbar", b.index)] = motion
            if not e["pose_measured"]:
                uncovered.setdefault("busbar position", []).append(b.index)
            elif any([self._over(np.hypot(dx, dy), "busbar", "pos_tol", cap.name, f"busbar {b.index}"),
                      self._over(dyaw, "busbar", "yaw_tol", cap.name, f"busbar {b.index}")]):
                findings.append(Finding("busbar_pose", float(np.hypot(dx, dy)), loc, box, cap.name,
                                        f"busbar {b.index}", e))
            # Gap at each terminal under it, from this same capture.
            worst = None
            for k, pol in b.terminals:
                pad = m.pads.get((k, pol))
                if pad is None or not _face_ok(pad.scan, pad.gold, p):
                    continue
                t = next(t for t in self.ref.labels.terminals if t.cell_index == k and t.polarity == pol)
                x, y = t.centre[:2]
                self._motions[("terminal", k, pol)] = _plane_motion(pad.scan.plane, pad.gold.plane, x, y)
                gap = _gap(s.plane, g.plane, pad.scan.plane, pad.gold.plane, x, y, cfg)
                self._gap_planes[(k, pol)] = (s.plane, g.plane, pad.scan.plane, pad.gold.plane)
                gaps[f"busbar {b.index} pin {t.pin}"] = {"capture": cap.name, "gap": gap}
                if worst is None or gap > worst[0]:
                    worst = (gap, t)
            if worst is not None and self._over(worst[0], "busbar", "gap_tol", cap.name, f"busbar {b.index}"):
                gap, t = worst
                findings.append(Finding("busbar_liftoff", gap, (t.centre[0], t.centre[1], t.top_z), box,
                                        cap.name, f"busbar {b.index}", {"max_gap": gap, "at_pin": t.pin}))
        meas["busbars"] = out
        meas["gaps"] = gaps

    def _carrier(self, per, findings, meas):
        cfg, q = self.cfg, self.p["carrier"]
        best = max(((cap, m.carrier) for cap, m, _, _ in per if m.carrier is not None),
                   key=lambda cp: cp[1].support, default=None)
        if best is None:
            return
        cap, pair = best
        if pair.scan is None:
            meas["carrier"] = {"capture": cap.name, "seen": False}
            return
        s, g = pair.scan.plane, pair.gold.plane
        dz = float(s.z(0, 0) - g.z(0, 0))
        tilt = float(np.degrees(np.arccos(np.clip(s.normal @ g.normal, -1, 1))))
        meas["carrier"] = {"capture": cap.name, "dz": dz, "tilt_deg": tilt}
        self._motions[("carrier",)] = _plane_motion(s, g, 0.0, 0.0)
        if any([self._over(dz, "carrier", "dz_tol", cap.name, "carrier"),
                self._over(tilt, "carrier", "tilt_tol", cap.name, "carrier")]):
            box = _box((-cfg.carrier_l / 2, -cfg.carrier_w / 2, cfg.z_cell_top),
                       (cfg.carrier_l / 2, cfg.carrier_w / 2, cfg.z_carrier_top + 6))
            findings.append(Finding("carrier_seating", dz, (0.0, 0.0, cfg.z_carrier_top), box, cap.name,
                                    "carrier", meas["carrier"]))

    def _seams(self, per, findings, meas, uncovered):
        cfg, q = self.cfg, self.p["seam"]
        planes = getattr(self, "_gap_planes", {})
        out = {}
        for i, seam in enumerate(self.ref.labels.seams):
            best = self._best_for_seam(per, i, q["offset_tol"])
            if best is None:
                uncovered.setdefault("seam", []).append(i)
                continue
            cap, pair, _ = best
            g, s = pair.gold, pair.scan
            t = next(t for t in self.ref.labels.terminals
                     if t.cell_index == seam.cell_index and abs(t.centre[1] - seam.start[1]) < 15)
            name = f"seam {i} (busbar {seam.busbar_index}, pin {t.pin})"
            c = np.array(g["centre_xy"])
            half = np.abs(np.array(g["u"])) * (g["nominal_length"] / 2 + q["along_margin"]) + \
                np.abs(np.array(g["v"])) * q["across"]
            box = _box((*(c - half), g["z"] - 2.0), (*(c + half), g["z"] + 1.0))
            loc = (float(c[0]), float(c[1]), g["z"])
            if s is None:
                out[i] = {"capture": cap.name, "seen": False}
                continue
            e = {"capture": cap.name, "coverage": s["coverage"], "length": s["length"],
                 "gold_length": g["length"]}
            found = []

            def over(value, key):
                return self._over(value, "seam", key, cap.name, name, step=g["across_step"], reads=e.get("reads", 1))
            # The largest busbar-to-pad gap under the stitch, from this same
            # capture: a busbar tilted on a chip opens toward one end, so its
            # ends, not its middle. Over a gap the melt runs down to bridge it
            # (weld.py) and that reshapes the whole bead, so the gap is then
            # the cause: report what it did (underfill, undercut, hole), not
            # every shape change it made.
            pl = planes.get((t.cell_index, t.polarity))
            gap = max(_gap(*pl, x, y, cfg) for x, y in (seam.start[:2], seam.end[:2])) if pl else 0.0
            e["gap_here"] = gap
            gapped = gap > self.p["busbar"]["gap_tol"]
            if g["coverage"] > 0.5 and s["coverage"] < q["missing_coverage"] and s["deep"] < q["hole_points"]:
                found.append(("missing_weld", 1.0))
            else:
                # A second look: the same pass flown again. Its readings' noise is new, so the mean has less.
                again = [m.seams[i] for c2, m, _, _ in per
                         if c2.name.startswith(cap.name + AGAIN) and i in m.seams and m.seams[i].scan is not None]
                reads = [bead_change(x.scan, x.gold, q) for x in (pair, *again)]
                e.update({k: float(np.mean([x[k] for x in reads])) for k in reads[0] if all(k in x for x in reads)})
                if again:
                    e["reads"] = len(reads)
                if not gapped and e["short"] > 0 and over(e["short"], "short_tol"):
                    found.append(("short_weld", e["short"]))
                if "offset" in e:
                    self._shape_read.add(i)
                    offset, sag, drift = e["offset"], e["sagitta"], e["drift"]
                    width, crown = e["width_change"], e["crown_change"]
                    if not gapped:
                        if over(sag, "arc_tol"):
                            found.append(("weld_arc", abs(sag)))
                        if over(offset, "offset_tol"):
                            found.append(("seam_deviation", offset))
                        if over(drift, "drift_tol"):
                            found.append(("weld_path_drift", drift))
                        if over(width, "width_tol"):
                            found.append(("width_deviation", (1 + width) * self.cfg.weld_stitch_w))
                    if over(crown, "crown_tol"):
                        found.append(("weld_underfill", -crown) if gapped and crown < 0 else ("reinforcement", crown))
                e["undercut"] = float(np.mean([x.scan["undercut"] - x.gold["undercut"] for x in (pair, *again)]))
                if e["undercut"] > 0 and over(e["undercut"], "undercut_tol"):
                    found.append(("weld_undercut", e["undercut"]))
                e["deep"] = s["deep"] - g["deep"]
                if e["deep"] >= q["hole_points"]:
                    found.append(("burn_through", 1.0))
            out[i] = e
            bead = self._motions.get(("busbar", seam.busbar_index), np.eye(4)).copy()
            # Shift the bead by its measured offset only when the offset stands
            # clear of the centreline's own noise; shifting by noise would
            # itself leave a residual beside every clean stitch.
            if "offset" in e and not gapped and abs(e["offset"]) > q["bead_shift_min"]:
                bead[:2, 3] += e["offset"] * np.asarray(g["v"], float)[:2]
            self._bead_motions[i] = bead
            for cls, mag in found:
                findings.append(Finding(cls, float(mag), loc, box, cap.name, name, e))
        meas["seams"] = out

    # residual regions ---------------------------------------------------------

    def _regions(self, per, findings):
        """Turn residual regions into findings, after removing what a feature
        finding or a measured pose already accounts for."""
        q = self.p["residual"]
        absorbing = [f for f in findings]
        read = {i: rect for _, m, _, _ in per for i, rect in self._bead_rects(m) if i in self._shape_read}
        for cap, m, regions, _ in per:
            # What earlier captures already reported absorbs this one's regions
            # too: a drop both sensors saw is one defect, not two. Not within a
            # capture, where two regions are two separate components.
            absorbing = absorbing + [f for f in findings[len(absorbing):]]
            explained = np.zeros(len(cap.points), bool)
            # Each outline with the band its own motion needs: a part that
            # moved 0.3 mm leaves residuals up to 0.3 mm either side of its
            # edges; one that did not leaves only sampling-phase flips.
            outlines: list[tuple[Rect, float]] = []
            for pair in list(m.terminals.values()) + list(m.busbars.values()):
                if pair.scan is not None:
                    explained[pair.scan.idx] = True
                g = pair.gold.rect
                if g is None:
                    continue
                band = max(q["edge_band"], m.gold.spacing)
                sc = pair.scan.rect if pair.scan is not None else None
                if sc is not None:
                    band += np.hypot(sc.cx - g.cx, sc.cy - g.cy) + \
                        np.radians(abs(sc.yaw_deg - g.yaw_deg)) * max(g.ex, g.ey) / 2
                    outlines.append((sc, band))
                outlines.append((g, band))
            # Cells that detection moved, the same way. A cell's cap meets the foam
            # pad beside it at the same height, so the step band cannot see that
            # edge, yet a shoulder and gap narrower than a snapshot's ray spacing
            # lie between them. A cell 0.167 mm shifted, measured to 5 um, left a
            # row of cap rays 0.5-1 mm deep there under a 0.25 mm misregistration:
            # a "missing region on aluminium_cap" on all 4 trials of one GRR part
            # (fixlist F10h, 18 Nov 2026). Only moved cells: an unmoved cap edge
            # keeps its full sensitivity to FOD and dents.
            #
            # Each cell's band is judged on its own: a moved edge explains residuals
            # along that edge, not a gap between two. Pooled, two neighbours' bands
            # (0.25 mm plus motion, each side) covered over half of the 1.5 mm foam
            # gap between them, and a wholly missing pad was dropped as edge noise
            # when rounding made every cell read 0.05 mm off (v4 missing_pad
            # L0_1_s4, 30 Dec 2026).
            cell_bands: list[list[tuple[Rect, float]]] = []
            for k in range(self.cfg.n_cells):
                mo = self._motions.get(("cell", k))
                if mo is None or not _moves(mo, self.p):
                    continue
                g = Rect(float(self.cfg.cell_centre_x(k)), 0.0, 0.0, float(self.cfg.cell_t), float(self.cfg.cell_w))
                c = mo @ np.array([g.cx, g.cy, 0.0, 1.0])
                dyaw = float(np.degrees(np.arctan2(mo[1, 0], mo[0, 0])))
                band = max(q["edge_band"], m.gold.spacing) + np.hypot(c[0] - g.cx, c[1] - g.cy) + \
                    np.radians(abs(dyaw)) * max(g.ex, g.ey) / 2
                cell_bands.append([(g, band), (Rect(float(c[0]), float(c[1]), dyaw, g.ex, g.ey), band)])
            # Weld beads too: alignment leaves up to half a profile pitch, and a
            # bead's ends and toes then leave slivers just like a part's edges.
            for pair in m.seams.values():
                g = pair.gold
                if g is None or "centre_xy" not in g:
                    continue
                u = np.asarray(g["u"], float)
                outlines.append((Rect(float(g["centre_xy"][0]), float(g["centre_xy"][1]),
                                      float(np.degrees(np.arctan2(u[1], u[0]))),
                                      float(g["nominal_length"]), float(self.cfg.weld_stitch_w)),
                                 max(q["edge_band"], m.gold.spacing)))
            for pair in list(m.pads.values()) + ([m.carrier] if m.carrier else []):
                if pair.scan is not None:
                    explained[pair.scan.idx] = True
            # A bead this capture's seam measurement judged accounts for what is
            # left on it. The module as measured moves beads but does not reshape
            # them, so an in-spec crown or width change remains as residual, and the
            # profilometer (~1 um noise) sees it as a dent or spatter: 10/10 in-spec
            # reinforcement modules rejected (1.7 arm column, 12 Nov 2026). Out of
            # spec, the seam's own finding covers it. The bead is as wide as its
            # widest in-spec width. Drops on a bead are
            # `_lumps`' job, judged against the bead's own shape (F20). Reshaping the
            # beads instead is deferred (status_update.md, "Deferred to refine").
            #
            # Whichever capture read the bead's shape, it is the same bead in all of
            # them. From 60 degrees a busbar shows as two strips, and the sweep
            # measured only the stitch on one: an in-spec 0.08 mm bow on the other
            # read as spatter (3 of 5 modules, fixlist F24).
            judged = list(read.values()) + [rect for i, rect in self._bead_rects(m) if i not in read]
            bare = short_bead_stretches(m.seams, self.p["seam"], self.cfg.weld_stitch_w)
            for reg in regions:
                if self._absorbed(reg, absorbing):
                    continue
                def edge_fraction(scan_idx, gold_pts):
                    pts = np.vstack([x for x in (cap.points[scan_idx], gold_pts) if len(x)])
                    # A drop above both faces is not the edge, wherever a moved part put it (F21).
                    near_edge = _near_outline(pts[:, :2], outlines) & (not reg.proud)
                    for rect in bare + judged:
                        near_edge |= _in_rect(pts[:, :2], rect, q["edge_band"])
                    if not reg.proud:
                        near_edge = _near_one_part(pts[:, :2], near_edge, cell_bands)
                    return (explained[scan_idx].sum() + near_edge.sum()) / max(len(pts), 1)

                frac = edge_fraction(reg.scan_idx, reg.gold_pts)
                if reg.core_scan_idx is not None:
                    frac = max(frac, edge_fraction(reg.core_scan_idx, reg.core_gold_pts))
                if frac > 0.5 or (reg.on_step > 0.5 and not reg.proud):
                    continue
                # Five sigma of a quiet scan is 0.007 mm, and no drop or dent is that shallow.
                if np.isfinite(reg.peak) and abs(reg.peak) < q["min_peak"]:
                    continue
                cls = self._region_class(reg)
                findings.append(Finding(cls, reg.peak if np.isfinite(reg.peak) else reg.area,
                                        reg.location, reg.bounds, cap.name, f"{reg.kind} region on {reg.material}",
                                        {"area_mm2": reg.area, "points": reg.n, "peak_mm": reg.peak,
                                         "missing_fraction": reg.missing_fraction}))

    def _bead_rects(self, m):
        """(seam, where its bead may lie) for every stitch this capture measured, as
        wide as the widest in-spec bead."""
        for i, pair in m.seams.items():
            g = pair.gold
            if pair.scan is None or g is None or "centre_xy" not in g:
                continue
            u = np.asarray(g["u"], float)
            yield i, Rect(float(g["centre_xy"][0]), float(g["centre_xy"][1]),
                          float(np.degrees(np.arctan2(u[1], u[0]))), float(g["nominal_length"]),
                          float(self.cfg.weld_stitch_w) * (1 + self.p["seam"]["width_tol"]))

    def _lumps(self, per, findings):
        """Drops on and beside beads (`bead_lumps`), from every capture that
        measured the bead. A bead with a finding of its own is left to it, and a
        drop already reported, by another capture or by the residuals, is one drop.

        The fixed scanner's noise makes a lump of 6 to 9 points, up to 0.19 mm, in one
        good module of a hundred. Leaving lumps to the finest scan of a bead stops that,
        but lost a real drop it took for the bead's end. So only the surface itself
        counts against a lump (`_denied`, F31)."""
        taken = {f.feature for f in findings}
        for cap, m, _, _ in per:
            for i, pair in m.seams.items():
                sc = pair.scan
                if sc is None or not sc["lumps"] or any(t.startswith(f"seam {i} (") for t in taken):
                    continue
                for lump in sc["lumps"]:
                    lo, hi = np.array(lump["lo"]), np.array(lump["hi"])
                    at = (lo + hi) / 2
                    if any(self._denied(lump, c2) for c2, m2, _, _ in per
                           if (p2 := m2.seams.get(i)) is not None and p2.scan is not None
                           and p2.scan["across_step"] < 0.5 * sc["across_step"]):
                        continue
                    if any(f.cls == "spatter" and np.all(at >= np.array(f.bounds[0]) - 0.5) and
                           np.all(at <= np.array(f.bounds[1]) + 0.5) for f in findings):
                        continue
                    findings.append(Finding("spatter", lump["height"], tuple(map(float, at)),
                                            (tuple(map(float, lo)), tuple(map(float, hi))), cap.name,
                                            f"lump on seam {i}",
                                            {"area_mm2": lump["area"], "points": lump["points"],
                                             "peak_mm": lump["height"]}))

    @staticmethod
    def _denied(lump: dict, finer: Capture) -> bool:
        """Does a finer scan show that nothing is there? It must have points beside most
        of the lump's own, and those must lie lower by more than half of what the lump
        stands up. A real drop's surface is in both scans, whatever either took it for."""
        from scipy.spatial import cKDTree

        at, over = lump["at"], lump["over"]
        lo, hi = at.min(axis=0) - 0.1, at.max(axis=0) + 0.1
        near = finer.points[np.all((finer.points[:, :2] >= lo[:2]) & (finer.points[:, :2] <= hi[:2]), axis=1)]
        near = near[np.abs(near[:, 2] - at[:, 2].mean()) < 1.0]
        if len(near) < len(at):
            return False
        beside = cKDTree(near[:, :2]).query_ball_point(at[:, :2], 0.08)
        drop = np.array([a[2] - np.median(near[j, 2]) if len(j) else np.nan for a, j in zip(at, beside)])
        seen = np.isfinite(drop)
        return bool(seen.mean() >= 0.7 and np.median(drop[seen]) > 0.5 * np.median(over[seen]))

    @staticmethod
    def _absorbed(reg: Region, findings) -> bool:
        x, y, z = reg.location
        for f in findings:
            (x0, y0, z0), (x1, y1, z1) = f.bounds
            if x0 - 1 <= x <= x1 + 1 and y0 - 1 <= y <= y1 + 1 and z0 - 1 <= z <= z1 + 1:
                return True
        return False

    def _region_class(self, reg: Region) -> str:
        q = self.p["residual"]
        if reg.kind == "raised":
            if reg.area <= q["blob_max_area"]:
                return "spatter" if self.stage == "post_weld" else "fod"
            return "anomaly"
        if reg.material == "foam":
            return "missing_pad"
        # Mostly lost rays alone could be a missing part; but if the rays that did
        # return read a depth, it is a dent. A dent in polished aluminium tilts the
        # surface off the sensor and loses most of its returns: 0.4 mm cap dents
        # with 51 % and 89 % lost were called `anomaly` (fixlist F10c, 16 Nov 2026).
        if reg.area <= q["dent_max_area"] and (reg.missing_fraction < 0.5 or np.isfinite(reg.peak)):
            return "handling_damage"
        return "anomaly"


def _plane_motion(scan: Plane, gold: Plane, x: float, y: float, pivot_z: float | None = None) -> np.ndarray:
    """The rigid correction taking a part whose top was fitted as `gold` to
    one fitted as `scan`: tilt its normal onto the scan normal about the top's
    point above (x, y), then lift it by the height difference there. A part that
    tilts on its seat turns about `pivot_z`, below its top, which goes sideways."""
    ng, ns = gold.normal, scan.normal
    axis = np.cross(ng, ns)
    sin, cos = np.linalg.norm(axis), float(ng @ ns)
    top = np.array([x, y, gold.z(x, y)])
    out = np.eye(4)
    if sin > 1e-12:
        out = trimesh.transformations.rotation_matrix(np.arctan2(sin, cos), axis / sin,
                                                      top if pivot_z is None else (x, y, pivot_z))
    now = out[:3, :3] @ top + out[:3, 3]
    out[2, 3] += scan.z(now[0], now[1]) - now[2]
    return out


def _planar(r2: np.ndarray, t2) -> np.ndarray:
    """A 2D rigid motion (x' = R x + t) as a 4x4."""
    out = np.eye(4)
    out[:2, :2], out[:2, 3] = r2, t2
    return out


def _moves(t: np.ndarray, p: dict) -> bool:
    """Does correction `t` move a point a part's size from its origin by more
    than identity_tol? (Not worth a recast otherwise.)"""
    angle = np.arccos(np.clip((np.trace(t[:3, :3]) - 1) / 2, -1, 1))
    return np.linalg.norm(t[:3, 3]) + angle * 200.0 > p["icp"]["identity_tol"]


def _terminal_entry(cap: Capture, pair, t, p: dict, height: float) -> dict:
    """One terminal as one capture saw it: height, tilt and outline motion
    against the golden capture. `height`: its top above the cell it stands on."""
    s, g = pair.scan, pair.gold
    entry = {"capture": cap.name, "pin": t.pin, "seen": _face_ok(s, g, p)}
    if entry["seen"]:
        zs = s.plane.z(s.rect.cx, s.rect.cy)
        zg = g.plane.z(g.rect.cx, g.rect.cy)
        tilt = float(np.degrees(np.arccos(np.clip(s.plane.normal @ g.plane.normal, -1, 1))))
        entry.update(dz=float(zs - zg), z=float(zs), tilt_deg=tilt,
                     dx=s.rect.cx - g.rect.cx, dy=s.rect.cy - g.rect.cy,
                     xy=(s.rect.cx, s.rect.cy), gold_xy=(g.rect.cx, g.rect.cy),
                     # How far its tilt alone carries the top sideways off its seat.
                     lean=tuple(map(float, height * (s.plane.normal - g.plane.normal)[:2])),
                     dyaw_deg=s.rect.yaw_deg - g.rect.yaw_deg, fine=g.rect.fine)
    return entry


def _bead_span(prof: dict, bin_: float) -> tuple[float, float] | None:
    """Along-seam extent (from, to) of the longest melted run in a seam
    profile (`measure_seam`), or None if nothing melted."""
    run = _longest_run(prof["has"])
    if run.stop == run.start:
        return None
    return float(prof["mids"][run.start] - bin_ / 2), float(prof["mids"][run.stop - 1] + bin_ / 2)


def _shortfall(scan: dict, gold: dict) -> float:
    """How much shorter the bead is than the golden one, as a fraction of the
    stitch's design length. Both lose the same bit of length to their round
    ends and stop crater, so the difference is in millimetres of stitch."""
    return (gold["length"] - scan["length"]) / gold["nominal_length"]


def bead_change(s: dict, g: dict, q: dict) -> dict:
    """How a bead (`measure_seam`) differs from the golden one: `short` always,
    and offset, sagitta, drift, width_change and crown_change when enough of the
    two overlap to say."""
    e = {"short": _shortfall(s, g)}
    both = s["has"] & g["has"] & (np.abs(s["mids"]) <= g["nominal_length"] / 2)
    ends = _bead_span(s, q["bin"])
    if ends is None:
        return e
    # The path is read away from the bead's ends: within a pool's radius of an
    # end the melt is fed from one side only, so the bead there lies where the
    # path was a little further in. Fitting a bow through the ends read it 8 %
    # short (fixlist F17).
    path = both & (s["mids"] >= ends[0] + q["end_margin"]) & (s["mids"] <= ends[1] - q["end_margin"])
    if path.sum() < 5:
        return e
    at = s["mids"][path]
    dc = s["centre"][path] - g["centre"][path]
    basis = np.column_stack([np.ones(len(at)), 1 - (2 * at / g["nominal_length"]) ** 2])
    coef, *_ = np.linalg.lstsq(basis, dc, rcond=None)
    # Drift: what is left of the path once offset and bow are out, as the
    # amplitude of the sine with the same RMS. A tilt of the path against the
    # busbar stays in: it is drift too, and fitting it away took part of a slow
    # wander with it. A path wanders over millimetres, while the scanner's noise is
    # new in every bin, so what changes from one bin to the next is noise and comes
    # off: 0.013 mm a bin on the fixed scanner, from the weld's dim flanks.
    left = dc - basis @ coef
    noise = np.mean(np.diff(left) ** 2) / 2
    e.update(offset=float(coef[0]), sagitta=float(coef[1]), drift=float(np.sqrt(2 * max(np.mean(left ** 2) - noise, 0.0))),
             width_change=float(np.nanmedian(s["width"][both]) / np.nanmedian(g["width"][both]) - 1),
             crown_change=float(np.nanmedian(s["crown"][both]) - np.nanmedian(g["crown"][both])))
    return e


def short_bead_stretches(seams: dict, q: dict, stitch_w: float) -> list[Rect]:
    """Where a bead measured shorter than the golden one differs from it at
    its ends: per seam, the stretch from each golden bead end back to the
    measured one and on into the bead by its stop crater (one stitch width:
    weld.py sinks the crater over the pool's size, so an early stop moves it
    too), the stitch's width across, in the scan's stitch frame.

    The module as measured keeps every bead at its design length, so a bead
    that stopped short -- by less than `short_tol`, or a `short_weld` finding
    would cover it -- leaves a dip there the depth of the crown, read as a
    0.2 mm dent (`handling_damage`). The seam measurement already judged that
    length, so residuals in these stretches are explained by it -- while the
    shortfall is within `short_tol`; past it a finding has to cover it.
    Found by 1.8: half the in-spec short welds were rejected for 'dents'."""
    out = []
    bin_ = q["bin"]
    for pair in seams.values():
        sc, g = pair.scan, pair.gold
        if sc is None or g is None:
            continue
        ss, gs = _bead_span(sc, bin_), _bead_span(g, bin_)
        if ss is None or gs is None or _shortfall(sc, g) > q["short_tol"]:
            continue
        u, c = np.asarray(sc["u"], float), np.asarray(sc["centre_xy"], float)
        yaw = float(np.degrees(np.arctan2(u[1], u[0])))
        for lo, hi in ((gs[0], ss[0] + stitch_w), (ss[1] - stitch_w, gs[1])):
            if hi - lo > stitch_w + 1e-9:          # the bead receded at this end
                mid = c + u * (lo + hi) / 2
                out.append(Rect(float(mid[0]), float(mid[1]), yaw, float(hi - lo), float(stitch_w)))
    return out


def _near_outline(xy: np.ndarray, rects: list[tuple[Rect, float]]) -> np.ndarray:
    """True for points within each rectangle's band of its edge."""
    near = np.zeros(len(xy), bool)
    for rect, band in rects:
        c, s = np.cos(np.radians(rect.yaw_deg)), np.sin(np.radians(rect.yaw_deg))
        d = xy - [rect.cx, rect.cy]
        u, v = d @ [c, s], d @ [-s, c]
        du, dv = np.abs(u) - rect.ex / 2, np.abs(v) - rect.ey / 2
        inside_band = (np.abs(du) <= band) & (dv <= band) | (np.abs(dv) <= band) & (du <= band)
        near |= inside_band
    return near


def _near_one_part(xy: np.ndarray, near: np.ndarray, parts: list[list[tuple[Rect, float]]]) -> np.ndarray:
    """`near`, plus the points within reach of the one part of `parts` that
    accounts for the most of them -- never of several parts pooled."""
    return max((near | _near_outline(xy, bands) for bands in parts), key=np.count_nonzero, default=near)


def scan_problem(path: Path, run: Path, stage: Stage) -> tuple[str, set]:
    """Why a saved scan cannot be used for detecting `stage` on `run`, or ''.
    Also returns the groups it was scanned with put back (--include), which
    the golden capture has to have too."""
    from .scan import labels_fingerprint

    meta = ScanResult.read_meta(path)
    src = meta.get("source") or {}
    rescan = f"rescan it: python -m defectgen.scan {run} --stage {stage} --sensor {meta['sensor']}"
    if not meta["has_index"]:
        return f"saved before scans recorded their ray index -- {rescan}", set()
    if not src:
        return f"does not record which module it scanned -- {rescan}", set()
    if src.get("stage") != stage:
        return f"a scan of stage {src.get('stage')}, not {stage}", set()
    if src.get("labels") != labels_fingerprint(run, stage):
        return f"the module was regenerated after this scan -- {rescan}", set()
    return "", set(src.get("include", []))


def detect(captures: list[Capture], stage: Stage, ref: Reference | None = None, **kw) -> DefectReport:
    return Detector(stage, ref, **kw).run(captures)


# -- command line ----------------------------------------------------------------

def main() -> None:
    import argparse

    from .evaluate import evaluate, format_table, to_json

    ap = argparse.ArgumentParser(prog="python -m defectgen.detect", description=__doc__.split("\n")[0])
    ap.add_argument("run", type=Path, help="a defectgen --out directory")
    ap.add_argument("--stage", default="post_weld")
    ap.add_argument("--scans", nargs="+", type=Path, default=None,
                    help="scan .npz files (default: every <run>/scans/<stage>_*.npz)")
    ap.add_argument("--include", nargs="+", default=[], metavar="GROUP",
                    help="groups the scans included that the stage normally leaves out (post_weld: cmc cover)")
    ap.add_argument("--no-align", dest="align", action="store_false")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s")

    named = args.scans is not None
    candidates = args.scans or sorted((args.run / "scans").glob(f"{args.stage}_*.npz"))
    scans, include = [], set(args.include)
    for path in candidates:
        why, inc = scan_problem(path, args.run, args.stage)
        if why and named:
            ap.error(f"{path}: {why}")
        if why:
            log.warning("skipping %s: %s", path.name, why)
            continue
        scans.append(path)
        include |= inc
    if not scans:
        ap.error(f"no usable {args.stage} scans in {args.run / 'scans'}; scan with "
                 f"python -m defectgen.scan {args.run} --stage {args.stage} --sensor line_scan")
    t0 = time.perf_counter()
    captures = [Capture.load(s) for s in scans]
    log.info("captures: %s", ", ".join(f"{c.name} ({len(c.points):,} pts)" for c in captures))
    ref = Reference(args.stage, include=sorted(include), run=args.run)
    report = detect(captures, args.stage, ref, align=args.align)
    out = args.out or args.run / "detections" / f"{args.stage}.report.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(report.to_json())
    log.info("%s: %d findings in %.1f s -> %s", report.result, len(report.findings),
             time.perf_counter() - t0, out)
    for f in report.findings:
        log.info("  %-18s %9.3f  %-34s  at (%.1f, %.1f, %.1f)  [%s]", f.cls, f.magnitude, f.feature,
                 *f.location, f.capture)
    if report.uncovered:
        log.info("not seen by any capture: %s",
                 "; ".join(f"{k}: {len(v)}" for k, v in report.uncovered.items()))
    labels = args.run / f"{args.stage}.labels.json"
    if labels.is_file():
        result = evaluate(report, json.loads(labels.read_text()))
        out.with_name(f"{args.stage}.evaluation.json").write_text(to_json(result))
        log.info("\n%s", format_table(result))


if __name__ == "__main__":
    main()
