"""S1b's equipment: does anything overlap while it works, and how much laser light leaves through the plate channels?

    ~/motobat/venv/bin/python analysis/s1b_check.py [--rays 100000] [--json data/safety/s1b_light.json]      (~30 s)

The side plates are loaded from outside the laser cell (1 Jan 2027): on each side a steel channel runs through the
side wall to a shelf, and inside the cell a plate leaves it through a slot (tools/line_cad.py s1b_plate_channel).
The channel is open to the person at the shelf all the time, so it must keep the light in by its shape alone.

Overlaps: intersection volumes of the real shapes, from a pallet passing to welding, and while a plate slides in.

Light: rays traced through the channel's STL, the worst case on purpose: no plates in it, and neither the module,
the heads nor the press in the way of the light.
  source   what the four welds scatter: all of the laser power P, as if the work absorbed nothing, spread like light
           off a matt surface (cosine law) from the seams facing that channel. Light that has bounced round the cell:
           the cell as an evenly lit box, E = P R / (A (1 - R)), A its inner surface, R = 0.8 its reflectance (A)
  path     opening (slot and feeder hole) -> 30 mm deep slot -> channel -> the plane of the side wall's outer face.
           At every bounce the ray keeps the share r, the channel's reflectance. Every surface matt, or every
           surface a mirror; the worse counts. r = 0: only what gets out in a straight line
  result   the brightest 26 x 24 mm patch of that plane, W/m^2 for each W of laser power
  limit    50 W/m^2 for the eye (5.0e-3 W/cm^2, 1.050-1.150 um, 10 s to 3e4 s), and 1e4 W/m^2 for the skin:
           ANSI Z136.1-2000 as printed in Northern Illinois University's Laser Safety Manual, tables A-C, read
           1 Jan 2027. The laser is on for 0.8 s a module, so the 10 s limit is the stricter one
  P        four heads with S4b's 8 kW each, 32 kW (A: S1b's laser is not chosen; 8 kW is the largest in the project)
  faults   'press empty': the interlock has failed and the raw beams cross the empty press. They hit the far
           channel's steel side; what gets in through the slot is traced the same way
Needed (PASS): under the limit for every r up to DARK, the darkest the channel's inside is asked to be: matt black, and
measured at 1070 nm, because what looks black need not be black there.
Control: the same channel without its slot wall (an open-sided stack, as it was until today) must come out far over the limit.

Not covered: how long the steel stands a raw beam (the guard's rating), and the joints round the channel.
"""
import argparse
import importlib.util
import itertools
import json
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh

ROOT = Path(__file__).resolve().parents[1]
MESH = ROOT / 'src/motobat_description/meshes/line'
spec = importlib.util.spec_from_file_location('line_cad', ROOT / 'tools/line_cad.py')
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)

EYE = 50.0                                 # W/m^2
DARK, CELL_R = 0.3, 0.8                    # reflectance at 1070 nm: the channel's inside (required), the cell's walls (A)
POWER = 32e3                               # W, all four beams (A)
WALLS = dict(x=(-0.680, 0.420), y=0.640, roof=1.400, t=0.050)      # m, line_layout.xacro s1b_*
X0, X1 = C.CH_X - C.CH_HALF, C.CH_X + C.CH_HALF                    # the channel's inside, mm
OPEN_X, Q = X1 + C.THROAT, C.PLATE_Q - 0.2                         # the slot's face in the cell, its inner edge
BEAM_R = 14.0                              # mm, a beam's radius at the head's window (station_server.py)


# --- overlaps ---------------------------------------------------------------------------------------------------
def part(name, x=0.0, y=0.0, z=0.0, rz=0.0, ry=0.0):
    m = trimesh.load_mesh(MESH / f'{name}.stl')
    for deg, ax in ((ry, [0, 1, 0]), (rz, [0, 0, 1])):
        if deg:
            m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(deg), ax))
    m.apply_translation([x, y, z])
    return m


def bx(x0, x1, y0, y1, z0, z1):
    return trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])


def walls():
    """S1b's enclosure, mm from the pallet-top datum, with the holes the two channels go through."""
    (a, b), y, t, f, r = (1e3 * v for v in WALLS['x']), 1e3 * WALLS['y'], 1e3 * WALLS['t'] / 2, C.FLOOR, 1e3 * WALLS['roof'] + C.FLOOR
    o = [bx(x - t, x + t, *s, f, r) for x in (a, b) for s in ((-y - t, -170), (170, y + t))]
    hole = (X0 - C.CH_T, X1 + C.CH_T, C.CH_FLOOR - C.CH_T, C.CH_ROOF + C.CH_T)
    for s in (-1, 1):
        ys = sorted((s * (y - t), s * (y + t)))
        o += [bx(a, hole[0], *ys, f, r), bx(hole[1], b, *ys, f, r), bx(*hole[:2], *ys, f, hole[2]), bx(*hole[:2], *ys, hole[3], r)]
    return o + [bx(a - t, b + t, -y - t, y + t, r, r + 50)]


def scene(back, open_, heads, z, plate=True, passing=False, feed=1.0):
    """back 1 = press arms parked, open_ 1 = shoes 5 mm off, heads 1 = drawn back, z = weld heads' height, feed = how far
    the next plate is from the channel (0) to the head (1)."""
    o = {'arm-': part('s1b_press_arm', -(177.5 + 5 * open_), 245 * back, 55), 'arm+': part('s1b_press_arm', 177.5 + 5 * open_, 245 * back, 55, ry=180),
         'press stand': part('s1b_press_base'), 'pin-': part('pallet_pin', -195, -88), 'pin+': part('pallet_pin', 195, -88),
         'pallet': bx(-202.5, 202.5, -100.5, 100.5, -20, 0), 'belt': bx(-900, 900, -140.5, 140.5, -170, -70),
         'module': bx(-177.48, 177.48, -73.98, 73.98, 4, 105)}
    for n, rz, s in (('+', 0, 1), ('-', 180, -1)):
        o['stand' + n] = part('s1b_side_stand', rz=rz)
        o['head' + n] = part('s1b_side_head', 0, s * (75.5 + 80 * heads), 54.5, rz=rz)
        o['weld' + n] = part('s1b_weld_pair', 0, s * 75.5, z, rz=rz)
        o['channel' + n] = part('s1b_plate_channel_' + ('hi' if s > 0 else 'lo'))
        o['feeder' + n] = part('s1b_plate_feeder', 0, s * (Q + C.FEED_Y / 2), 0)
        if plate:
            x, y = C.CH_X * (1 - feed), sorted((s * (74.02 + 80 * heads), s * (75.48 + 80 * heads)))
            o['plate' + n] = bx(x - 177.5, x + 177.5, *y, 4.01, 105)
        o['stack' + n] = bx(C.CH_X - 177.5, C.CH_X + 177.5, *sorted((s * 155.52, s * 454)), 4.01, 105)
    for i, w in enumerate(walls()):
        o[f'wall{i}'] = w
    if passing:
        o.update({'pallet': bx(-900, 900, -100.5, 100.5, -20, 0), 'module': bx(-900, 900, -75.5, 75.5, 4, 107), 'pin-': bx(-900, 900, -94, -82, 0, 135)})
        del o['pin+']
    return o


def cases():
    yield 'a pallet passes, all parked', scene(1, 1, 1, 54.5, passing=True)
    for f in (0.0, 0.1, 0.25, 0.5, 0.75, 0.9):
        yield f'a plate {f:.0%} of the way in', scene(1, 1, 1, 54.5, feed=f, passing=True)
    for b in (0.75, 0.5, 0.25, 0.0):
        yield f'press swinging in, {b:.0%} back', scene(b, 1, 1, 54.5)
    for h in (1.0, 0.5, 0.0):
        yield f'pressed, heads {h:.0%} back', scene(0, 0, h, 54.5)
    for z in (14.0, 54.5, 94.0):
        yield f'welding {z:.0f} mm up', scene(0, 0, 0, z)


def volume(a, b):
    if np.any(a.bounds[0] > b.bounds[1]) or np.any(b.bounds[0] > a.bounds[1]):
        return 0.0
    v = trimesh.boolean.intersection([a, b], engine='manifold')
    return 0.0 if v.is_empty else abs(v.volume)


def overlaps():
    ride, bad, n = {'pallet', 'pin-', 'pin+', 'module'}, [], 0
    for title, o in cases():
        n += 1
        for a, b in itertools.combinations(o, 2):
            if {a, b} <= ride or a[:4] == b[:4] == 'wall':
                continue
            v = volume(o[a], o[b])
            if v > 1.0:
                bad.append(f'{title}: {a} / {b} {v:.0f} mm3')
    for z in (14.0, 54.5, 94.0):                                       # the beams' way to the seams
        o = scene(0, 0, 0, z, plate=False)
        for sx, sy in itertools.product((-1, 1), (-1, 1)):
            p, u = np.array([sx * C.SEAM_X, sy * C.PLATE_Y, z]), np.array([-sx * math.sin(C.TILT), sy * math.cos(C.TILT), 0.0])
            q, w = np.array([0, 0, 1.0]), np.cross(u, [0, 0, 1.0])
            ring = [q * math.cos(a) + w * math.sin(a) for a in np.linspace(0, 2 * math.pi, 24)]
            cone = trimesh.convex.convex_hull(np.array([p + u * .5 + r for r in ring] + [p + u * 174 + BEAM_R * r for r in ring]))
            bad += [f'beam {sx:+d}{sy:+d} at {z:.0f} mm: blocked by {k}' for k, m in o.items() if volume(cone, m) > 0.5]
    return n, bad


# --- light ------------------------------------------------------------------------------------------------------
def rayscene(mesh):
    s = o3d.t.geometry.RaycastingScene()
    s.add_triangles(o3d.core.Tensor(np.asarray(mesh.vertices, np.float32)), o3d.core.Tensor(np.asarray(mesh.faces, np.uint32)))
    return s


def matt(n, rng):
    """Directions spread by the cosine law about the unit normals n."""
    a, r2 = 2 * math.pi * rng.random(len(n)), rng.random(len(n))
    t = np.where(np.abs(n[:, :1]) < 0.9, [[1.0, 0, 0]], [[0, 1.0, 0]])
    u = np.cross(n, t)
    u /= np.linalg.norm(u, axis=1)[:, None]
    return np.sqrt(r2)[:, None] * (np.cos(a)[:, None] * u + np.sin(a)[:, None] * np.cross(n, u)) + np.sqrt(1 - r2)[:, None] * n


# planes a ray is followed to: axis, place, direction, and the rectangle on the other two axes (mm)
OUTSIDE = (1, C.WALL_OUT, 1, ((X0, X1), (C.CH_FLOOR, C.CH_ROOF)))      # the side wall's outer face, inside the channel
INTO_SLOT = (0, OPEN_X - 1e-3, -1, ((Q, Q + C.FEED_Y), (C.CH_FLOOR, C.FEED_Z[1])))


def trace(rs, p, d, w, r, mirror, rng, plane=OUTSIDE, bounces=300):
    """Follow rays (mm) until they cross the plane. Returns (points, directions, weights) there."""
    ax, at, sign, ((u0, u1), (v0, v1)) = plane
    u, v = (k for k in range(3) if k != ax)
    out, floor = [], 1e-7 * w.max()                                    # weaker rays are dropped
    for _ in range(bounces):
        h = rs.cast_rays(o3d.core.Tensor(np.hstack([p, d]).astype(np.float32)))
        t, n = h['t_hit'].numpy().astype(float), h['primitive_normals'].numpy().astype(float)
        with np.errstate(divide='ignore', invalid='ignore'):
            tc = np.where((sign * d[:, ax] > 0) & (sign * p[:, ax] < sign * at), (at - p[:, ax]) / d[:, ax], np.inf)
        q = p + d * np.where(np.isfinite(tc), tc, 0.0)[:, None]
        gone = (tc < t) & (q[:, u] > u0) & (q[:, u] < u1) & (q[:, v] > v0) & (q[:, v] < v1)
        out.append((q[gone], d[gone], w[gone]))
        on = np.isfinite(t) & ~gone & (w * r > floor)
        if not on.any():
            break
        p, d, w, n = p[on] + d[on] * t[on, None], d[on], w[on] * r, n[on]
        n *= -np.sign((n * d).sum(1))[:, None]
        d = d - 2 * (d * n).sum(1)[:, None] * n if mirror else matt(n, rng)
        p = p + 2e-3 * n
    return tuple(np.concatenate(c) for c in zip(*out))


def brightest(hits):
    """W/m^2 of the brightest patch."""
    q, _, w = hits
    h, _, _ = np.histogram2d(q[:, 0], q[:, 2], bins=(14, 5), range=((X0, X1), (C.CH_FLOOR, C.CH_ROOF)), weights=w)
    return h.max() / ((X1 - X0) * (C.CH_ROOF - C.CH_FLOOR) / 70 * 1e-6)


def opening(n, rng, wall=True):
    """n points spread evenly over the way into the channel, and its area (mm^2). wall=False: the whole side is open."""
    if not wall:
        y1 = 454.0
        return np.column_stack([np.full(n, X1 - 0.5), rng.uniform(Q, y1, n), rng.uniform(C.CH_FLOOR, C.CH_ROOF, n)]), (y1 - Q) * (C.CH_ROOF - C.CH_FLOOR)
    a = np.array([C.SLOT * (C.FEED_Z[0] - C.CH_FLOOR), C.FEED_Y * (C.FEED_Z[1] - C.FEED_Z[0])])
    hole = rng.random(n) < a[1] / a.sum()
    y = Q + rng.random(n) * np.where(hole, C.FEED_Y, C.SLOT)
    z = np.where(hole, rng.uniform(*C.FEED_Z, n), rng.uniform(C.CH_FLOOR, C.FEED_Z[0], n))
    return np.column_stack([np.full(n, OPEN_X - 1e-3), y, z]), a.sum()


def scattered(rs, z, r, mirror, n, rng, wall=True):
    """W/m^2 outside per W of laser power while the seams are welded at height z."""
    p, area = opening(n, rng, wall)
    rays = []
    for sx in (-1, 1):                                                 # the two seams that face this channel, P/4 each
        v = p - np.array([sx * C.SEAM_X, C.PLATE_Y, z])
        dist = np.linalg.norm(v, axis=1)
        d = v / dist[:, None]
        rays.append((p, d, 0.25 / math.pi * np.maximum(d[:, 1], 0) * np.maximum(-d[:, 0], 0) / dist ** 2 * area / n))
    (a, b), y, t, roof = WALLS['x'], WALLS['y'], WALLS['t'], WALLS['roof']
    lx, ly = b - a - t, 2 * y - t
    inside = 2e6 * (lx * ly + lx * roof + ly * roof)                   # mm^2
    rays.append((p, matt(np.tile([-1.0, 0, 0], (n, 1)), rng), np.full(n, CELL_R / (inside * (1 - CELL_R)) * area / n)))
    return brightest(trace(rs, *(np.concatenate(v) for v in zip(*rays)), r, mirror, rng))


def raw(rs, z, r, mirror, n, rng):
    """The same with the press empty: the -y side's upstream beam runs on through it towards this channel (P/4).
    Few of its rays get into the slot, so each of those goes on as many."""
    k = math.tan(math.atan(BEAM_R / (1e3 * 0.200)))
    a, q = 2 * math.pi * rng.random(n), k * np.sqrt(rng.random(n))
    u = np.array([-math.sin(C.TILT), math.cos(C.TILT), 0.0])
    d = u + (q * np.cos(a))[:, None] * np.array([0, 0, 1.0]) + (q * np.sin(a))[:, None] * np.cross(u, [0, 0, 1.0])
    d /= np.linalg.norm(d, axis=1)[:, None]
    p = np.tile([-C.SEAM_X, -C.PLATE_Y, z], (n, 1))
    p, d, w = trace(rs, p, d, np.full(n, 0.25 / n), r, mirror, rng, INTO_SLOT)
    if not len(w):
        return 0.0
    m = max(1, n // len(w))
    return brightest(trace(rs, *(np.repeat(v, m, axis=0) for v in (p, d)), np.repeat(w / m, m), r, mirror, rng))


def light(n, seed=0):
    rs, rng, rows = rayscene(part('s1b_plate_channel_hi')), np.random.default_rng(seed), []
    for r in (0.0, 0.1, 0.2, DARK, 0.5, 0.7):
        for mirror in (False, True):
            s = max(scattered(rs, z, r, mirror, n, rng) for z in (14.0, 54.0, 94.0))
            f = max(raw(rs, z, r, mirror, 2 * n, rng) for z in (14.0, 54.0, 94.0))
            rows.append(dict(reflectance=r, surface='mirror' if mirror else 'matt', scattered=s * POWER, press_empty=f * POWER))
    return rows, max(scattered(rs, z, DARK, False, n, rng, wall=False) for z in (14.0, 54.0, 94.0)) * POWER


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--rays', type=int, default=100_000)
    ap.add_argument('--json', type=Path, default=ROOT / 'data/safety/s1b_light.json')
    a = ap.parse_args()
    with ProcessPoolExecutor(1) as ex:                                 # the two halves side by side
        other = ex.submit(overlaps)
        rows, control = light(a.rays)
        n, bad = other.result()
    print(f'{n} working positions, and the four beams at three heights: {"nothing overlaps" if not bad else ""}', *bad, sep='\n   ', flush=True)
    print(f'light at the channel\'s opening outside, W/m^2, all four beams at {POWER / 4e3:.0f} kW (limit for the eye {EYE:.0f}):')
    print('   reflectance  surface   welding   press empty, interlock failed')
    for q in rows:
        print(f'   {q["reflectance"]:11.1f}  {q["surface"]:7s} {q["scattered"]:8.2f} {q["press_empty"]:10.2f}'
              f'{"   <- over the limit" if max(q["scattered"], q["press_empty"]) >= EYE else ""}')
    worst = max(max(q['scattered'], q['press_empty']) for q in rows if q['reflectance'] <= DARK)
    straight = max(max(q['scattered'], q['press_empty']) for q in rows if q['reflectance'] == 0)
    print(f'   no straight way out: {"yes" if straight == 0 else "NO"}; inside no brighter than {DARK}: worst {worst:.1f}, {EYE / worst:.0f} times under the limit')
    print(f'   control, no slot wall: {control:.0f}{"" if control > EYE else "  THE CHECK CANNOT FAIL"}')
    ok = not bad and straight == 0 and worst < EYE < control
    print('PASS' if ok else 'FAIL')
    a.json.parent.mkdir(parents=True, exist_ok=True)
    a.json.write_text(json.dumps(dict(power=POWER, limit=EYE, rows=rows, control=control, overlaps=bad), indent=1))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
