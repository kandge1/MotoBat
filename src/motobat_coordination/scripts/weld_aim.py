"""Aiming the 24 welds from what S3b measured. (1 Jan 2027; plain numpy, no ROS)

Without this the GP25 welds where it was taught, and hopes every busbar is there. But S3b has just measured
every busbar, and where the module sits on its pallet stop. So S3b sends S4b a DefectReport, and S4b moves
each of its 24 weld points to where the copper really is:

  across the line (y)   onto the busbar's centreline, including its rotation
  along the line (x)    to the middle of the stretch where busbar and terminal overlap. That is not simply
                        "follow the busbar": the terminal underneath did not move with it. At a busbar's end
                        the overlap is 13.5 mm and the seam 12 mm, so a busbar 0.4 mm off along the line
                        needs the seam moved by 0.2, not by 0.4.

The arm does not change its path. The scanner's mirrors take the shift (a round field 25 mm across), so no
move gets slower. S4b refuses to weld a module it has no report for: this weld can't be undone.

What the report can't tell S4b: how far the pallet stopped from the same place at S4b as at S3b, and the
scanner's own errors. Those stay, and simulated() adds them, so the line run shows the error that is left.

Frames: mm and degrees, x along the line, y across, origin the centre of the pallet stop. Busbar errors
(dx, dy, dyaw) are relative to the module, as in the report; 'module' is the module on the stop.
"""
from __future__ import annotations

import math
import zlib

import numpy as np

CELL_X = [(k - 5.5) * 28.0 for k in range(12)]
# defectgen's busbar numbering: index -> (centre x, centre y, length, terminals under it)
BARS = {0: (-84.0, -57.5, 148.5, range(0, 6)), 1: (0.0, 57.5, 148.5, range(3, 9)), 2: (84.0, -57.5, 148.5, range(6, 12)),
        3: (-126.0, 57.5, 64.5, range(0, 3)), 4: (126.0, 57.5, 64.5, range(9, 12))}
PAD_X, SEAM_L = 18.5, 12.0          # terminal pad along x, seam length (module_spec.md 5)
FIELD = 25.0                        # mm, the scanner's field (S, project_plan.md 4A.7)

# S3b's accuracy on a busbar, one sigma: 875 busbars in 175 modules of V6G, fixed+arm (D; analysis/weld_aim_check.py)
S3B_SD = (0.0017, 0.0055, 0.0125)   # mm, mm, deg
S3B_MODULE_SD = (0.0003, 0.0006, 0.0003)     # and on the module as a whole, against the scan's own frame (D, same run)
# what is left at S4b (docs/error_budget.md 3)
STOP_SD, STOP_YAW_SD = 0.03, 0.01   # mm, deg: a pallet stop, each time (A)
CAL = 0.05                          # mm: what calibrating the scanner leaves behind, always the same way (A)
BEAM_SD = math.hypot(0.02 / 3, 0.03 / 3)     # mm: GP25 and scanner repeatability (S)
# the busbars S3b lets through: detect.yaml busbar.pos_tol and yaw_tol (A). Worse ones go to rework.
BAR_TOL, BAR_YAW_TOL = 0.20, 0.10   # mm, deg


def compose(a, b):
    """Pose b, given in the frame of pose a, seen from a's own frame. (x mm, y mm, yaw deg)"""
    c, s = math.cos(math.radians(a[2])), math.sin(math.radians(a[2]))
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def aim(bars=None, module=(0.0, 0.0, 0.0)):
    """The 24 weld points {(terminal 0..11, row +1 / -1): (x, y)}. bars: {index: (dx, dy, dyaw)}.
    With no arguments: the taught points."""
    bars, out = bars or {}, {}
    for i, (cx, cy, length, terminals) in BARS.items():
        dx, dy, dyaw = bars.get(i, (0.0, 0.0, 0.0))
        for k in terminals:
            lo = max(cx + dx - length / 2, CELL_X[k] - PAD_X / 2)
            hi = min(cx + dx + length / 2, CELL_X[k] + PAD_X / 2)
            x = (lo + hi) / 2
            y = cy + dy + math.radians(dyaw) * (x - cx - dx)
            out[(k, 1 if cy > 0 else -1)] = compose(module, (x, y, 0.0))[:2]
    return out


def worst_miss(beam, target):
    """Largest distance (mm) between where the beam goes and where it should: (along the line, across it)."""
    d = np.array([np.subtract(beam[j], target[j]) for j in target])
    return float(np.abs(d[:, 0]).max()), float(np.abs(d[:, 1]).max())


# --- the report ------------------------------------------------------------------------------------------
def from_report(r):
    """(bars, module) from a defectgen pre_weld report (a dict). The module's pose is the registration's:
    its transform carries the scan onto the nominal module, so the module sits at the inverse."""
    bars = {int(i): (b['dx'], b['dy'], b['dyaw_deg']) for i, b in r['measurements']['busbars'].items() if b.get('pose_measured')}
    T = np.linalg.inv(np.array(next(c['icp']['transform'] for c in r['captures'] if 'transform' in c.get('icp', {}))))
    return bars, (float(T[0, 3]), float(T[1, 3]), math.degrees(math.atan2(T[1, 0], T[0, 0])))


def from_measurements(ms):
    """(bars, module) from a DefectReport message's measurements: kinds 'busbars' (id = the busbar) and 'module'."""
    bars, module = {}, None
    for m in ms:
        v = {kv.key: kv.value for kv in m.values}
        pose = (v.get('dx'), v.get('dy'), v.get('dyaw_deg'))
        if None in pose or not m.seen:
            continue
        if m.kind == 'busbars':
            bars[int(m.id)] = pose
        elif m.kind == 'module':
            module = pose
    return bars, module


def usable(bars, module):
    """None if S4b can aim with this, else the reason it must not weld."""
    missing = sorted(set(BARS) - set(bars))
    if missing:
        return f'busbar {missing} not measured'
    if module is None:
        return 'module not located on the stop'
    return None


# --- a module as it might really be, for the line simulation ---------------------------------------------
def simulated(module_id):
    """The same module_id gives every station the same module. Returns a dict: 'bars' and 'at_s3b' (true),
    's3b_bars', 's3b_module' (what S3b reads), 'at_s4b' (the pallet stops again), 'beam' (S4b's own error)."""
    g = np.random.default_rng(zlib.crc32(module_id.encode()))

    def stop():
        return np.array([g.normal(0, STOP_SD), g.normal(0, STOP_SD), g.normal(0, STOP_YAW_SD)])
    bars = {}
    for i in BARS:
        r, a = BAR_TOL * math.sqrt(g.uniform()), g.uniform(0, 2 * math.pi)
        bars[i] = (r * math.cos(a), r * math.sin(a), g.uniform(-BAR_YAW_TOL, BAR_YAW_TOL))
    on_pallet = np.array([g.normal(0, STOP_SD), g.normal(0, STOP_SD), g.normal(0, STOP_YAW_SD)])   # as S1 left it
    s3b = on_pallet + stop()
    return dict(bars=bars, at_s3b=tuple(s3b), at_s4b=tuple(on_pallet + stop()),
                s3b_bars={i: tuple(np.add(b, g.normal(0, S3B_SD))) for i, b in bars.items()},
                s3b_module=tuple(s3b + g.normal(0, S3B_MODULE_SD)),
                beam=(CAL + g.normal(0, BEAM_SD), CAL + g.normal(0, BEAM_SD)))


def score(sim, points):
    """Where the beam really lands if S4b welds at `points`, against the true copper: (along, across) mm."""
    return worst_miss({j: np.add(p, sim['beam']) for j, p in points.items()}, aim(sim['bars'], sim['at_s4b']))
