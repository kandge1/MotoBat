#!/usr/bin/python3
"""Where the S3 arms' laser line lands on the module, for RViz. (1 Jan 2027, task 3.7; numpy only)

station_server.py draws it while an inspection arm flies: the sheet of light from the LJ-X8200, the bright line where
it meets the module, and the surface it has passed over so far.

The laser spreads one beam into a flat sheet. In the scanner's own frame (ljx_laser: z along the beam, x along the
line) that sheet is the plane y = 0. So the line is found in two steps:

  1. Cut every triangle of the module with that plane. Each triangle that is cut leaves a short straight piece.
  2. Send rays out of the laser inside the plane, each with its own slope u = x / z. A ray meets a piece where
     x - u z changes sign along it. The nearest meeting point is where the light stops.

It is a picture, not the scan: a clean module, no noise, and no check that the camera beside the laser can see the spot.
The scans the detector works on are defectgen's.
"""
import sys
from pathlib import Path

import numpy as np

# LJ-X8200 (S: Keyence data sheet and drawing): reference distance 245 mm from the head's far face, which lies 30 mm
# below the laser's window, +-34 mm of range; the line is 64 mm wide at the near end and 80 mm at the far end
NEAR, FAR, W_FAR = 0.241, 0.309, 0.080
SLOPE = W_FAR / 2 / FAR                 # x / z at the sheet's edge
RAYS = 161                              # 0.5 mm apart at the far end


def box(size, centre):
    """A box as 12 triangles."""
    s, c = np.asarray(size, float) / 2, np.asarray(centre, float)
    p = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * s + c
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([p[[a, b, c_]] for a, b, c2, d in f for a, b, c_ in ((a, b, c2), (a, c2, d))])


def read_stl(path):
    """A binary STL's triangles in its own units, (n, 3, 3)."""
    data = Path(path).read_bytes()
    rec = np.frombuffer(data, dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')], count=int.from_bytes(data[80:84], 'little'), offset=84)
    return rec['v'].astype(float)


def profile(tris, T, rays=RAYS, slope=SLOPE):
    """How far along the beam each ray gets before it meets one of `tris` (inf: nothing there).
    tris (n, 3, 3) in m; T: the scanner's frame in the same frame as tris (4 x 4). Returns (slopes, distances)."""
    u = np.linspace(-slope, slope, rays)
    z = np.full(rays, np.inf)
    R, t = T[:3, :3], T[:3, 3]
    y = (tris.reshape(-1, 3) @ R[:, 1] - t @ R[:, 1]).reshape(-1, 3)
    up = y >= 0
    n_up = up[:, 0].astype(np.int8) + up[:, 1] + up[:, 2]
    hit = (n_up == 1) | (n_up == 2)                              # the sheet passes through these
    if not hit.any():
        return u, z
    v, y = (tris[hit] - t) @ R, y[hit]
    lone = np.argmax((y >= 0) == ((y >= 0).sum(1) == 1)[:, None], axis=1)        # the corner alone on its side
    k = np.arange(len(v))
    ends = []
    for other in ((lone + 1) % 3, (lone + 2) % 3):
        s = y[k, lone] / (y[k, lone] - y[k, other])
        ends.append(v[k, lone] + s[:, None] * (v[k, other] - v[k, lone]))
    (x0, _, z0), (x1, _, z1) = ends[0].T, ends[1].T
    near = (np.minimum(x0 - slope * z0, x1 - slope * z1) <= 0) & (np.maximum(x0 + slope * z0, x1 + slope * z1) >= 0) & (np.maximum(z0, z1) > 0)
    x0, z0, x1, z1 = x0[near], z0[near], x1[near], z1[near]      # the rest lie beside the sheet of light
    if not len(x0):
        return u, z
    f0, f1 = x0[:, None] - z0[:, None] * u, x1[:, None] - z1[:, None] * u
    cross = (f0 <= 0) != (f1 <= 0)
    with np.errstate(divide='ignore', invalid='ignore'):
        d = z0[:, None] + f0 / (f0 - f1) * (z1 - z0)[:, None]
    d = np.where(cross & (d > 1e-4), d, np.inf)
    return u, d.min(0)


def points(u, z):
    """The rays' ends in the scanner's frame."""
    return np.column_stack([u * z, np.zeros_like(z), z])


def in_range(z):
    return (z >= NEAR) & (z <= FAR)


def colour(h, low=0.094, high=0.106):
    """Height above the pallet (m) as a colour: blue up to 94 mm (the walls), then green to red over the 12 mm in which
    the terminals, busbars and plate edges end. Height, not distance from the scanner: two passes over one spot agree."""
    r = np.clip((np.asarray(h) - low) / (high - low), 0, 1)
    stops = np.array([(0.10, 0.45, 1.0), (0.10, 0.85, 0.85), (0.30, 0.90, 0.25), (1.0, 0.85, 0.15), (1.0, 0.25, 0.15)])
    return np.column_stack([np.interp(r, np.linspace(0, 1, len(stops)), stops[:, c]) for c in range(3)])


def samples(pts, a, b, step):
    """Joint values at a, a + step, ... up to b of a timed trajectory [(q, t), ...], straight between its points."""
    t = np.array([p[1] for p in pts])
    q = np.array([p[0] for p in pts], float)
    at = a + step * np.arange(int((b - a) / step + 1e-9) + 1)
    return np.column_stack([np.interp(at, t, q[:, j]) for j in range(q.shape[1])])


if __name__ == '__main__':
    sys.exit(__doc__)
