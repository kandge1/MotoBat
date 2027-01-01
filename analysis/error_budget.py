"""The numbers in docs/error_budget.md. (1 Jan 2027; numpy, ~20 s)

    ~/motobat/venv/bin/python analysis/error_budget.py

Errors in mm and degrees. An offset is the same every time and adds directly; random parts add as the root
of the sum of squares. "Total" is offset + 3 sigma. Sources and S/A tags: docs/error_budget.md.
"""
import sys
from itertools import combinations
from math import erfc, radians, sqrt
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/motobat_coordination/scripts'))
import cell_buffer as CB  # noqa: E402
import stack_press as SP  # noqa: E402
import weld_aim as WA  # noqa: E402


def rss(*s):
    return sqrt(sum(v * v for v in s))


rng = np.random.default_rng(1)
TCP = (0.05, 0.15, 0.10)                 # mm, mm, deg: an uncalibrated gripper (A, s1_station.py)
JAW, JAW_YAW, REP7 = 0.02, 0.05, 0.01    # cell gripper noise (A); GP7 +-0.03 mm is 3 sigma (S)
PALLET, PALLET_YAW = 0.03, 0.01          # sigma of a stopped pallet (A; PE 2 is +-0.1 mm, S)
REP4, REP25, SCANNER = 0.01 / 3, 0.02 / 3, 0.03 / 3      # GP4, GP25, scanner (S)
PIN_GAP = (18 + 17) / 2000               # largest sideways play of a 12 mm H7/g6 pin in its bush
NEST = 0.05 / 3                          # part in its magazine nest, +-0.05 (A)
CAL = 0.05                               # what a calibration leaves behind (A)
MEAS = rss(WA.S3B_SD[1], 67.5 * radians(WA.S3B_SD[2]))   # S3b on a busbar, at its outermost weld (D: analysis/weld_aim_check.py)


def outside(limit, sigma):
    return erfc(limit / sigma / sqrt(2))


# --- a busbar on uneven terminals -----------------------------------------------------------------------
BARS = [[0, 1, 2], [3, 4, 5, 6, 7, 8], [9, 10, 11], [0, 1, 2, 3, 4, 5], [6, 7, 8, 9, 10, 11]]
EI = 117e3 * 12 * 1.5 ** 3 / 12          # N mm^2: copper, 12 x 1.5 mm (textbook modulus)


def stiffness(n, L=28.0):
    """Bending stiffness of a bar held at n equally spaced points (the natural cubic spline's energy)."""
    Q, R = np.zeros((n - 2, n)), np.zeros((n - 2, n - 2))
    for i in range(n - 2):
        Q[i, i:i + 3] = np.array([1, -2, 1]) / L
        R[i, i] = 4 * L / 6
        if i:
            R[i, i - 1] = R[i - 1, i] = L / 6
    return EI * Q.T @ np.linalg.inv(R) @ Q


def gaps(h, P):
    """Gap over each terminal (heights h, one row per bar) with P newtons pressed on every joint: try every
    set of touching terminals, keep the one where nothing overlaps and every touching terminal pushes up."""
    m, n = h.shape
    K, out, todo = stiffness(n), np.full((m, n), np.nan), np.ones(m, bool)
    for r in range(n, 1, -1):
        for c in combinations(range(n), r):
            if not todo.any():
                return out
            c, f = list(c), [i for i in range(n) if i not in c]
            u = h[todo].copy()
            if f:
                u[:, f] = np.linalg.solve(K[np.ix_(f, f)], (-P - u[:, c] @ K[np.ix_(c, f)]).T).T
            push = u @ K + P
            ok = (u - h[todo] > -1e-9).all(1) & (push[:, c] > -1e-9).all(1)
            idx = np.flatnonzero(todo)[ok]
            out[idx] = (u - h[todo])[ok]
            todo[idx] = False
    return out


def busbars(sd_cell, sd_term, P, n=4000):
    """Worst joint gap of each of n modules."""
    cell = rng.normal(0, sd_cell, (n, 12)) if sd_cell else np.zeros((n, 12))
    return np.max([np.nanmax(gaps(cell[:, b] + rng.normal(0, sd_term, (n, len(b))), P), 1) for b in BARS], 0)


def main():
    print('1 CELLS')
    xy, yaw = rss(JAW, REP7), JAW_YAW
    loop = sqrt(1 + 0.5 / 1.5)           # the K = 0.5 loop passes on a little of the last cell's noise
    print(f'  placed, after the loop: position sigma {xy * loop:.3f} (total {3 * xy * loop:.2f}, limit 0.20); yaw sigma {yaw * loop:.3f} '
          f'(total {3 * yaw * loop:.2f}, limit 0.10: {outside(0.10, yaw * loop):.1%} of cells out)')
    print(f'  squeezed: yaw left {SP.yaw_left(1.0):.4f} deg; floor friction holds {SP.FRICTION:.1f} N per cell against {SP.FORCE:.0f} N')
    for tol in (0.5, 0.1):
        t = SP.CELL_T + rng.normal(0, tol / 3, (4000, 12))
        rows = [('press to a force', SP.press(t, 'force')), ('press to a length', SP.press(t))]
        g = t[:600] + rng.normal(0, CB.GAUGE_SD, (600, 12))            # ordered by what the gauge reads
        rows.append(('length, best order', SP.press(np.array([v[SP.best_order(m, 60, rng)] for v, m in zip(t, g)]))))
        x, f, ln = rows[-1][1]                                         # the side plates give a little: every cell moves out in proportion
        rows.append(('... press open', (x + SP.NOMINAL * SP.side_plates()[0] / 355.0, f, ln)))
        for name, (x, f, ln) in rows:
            s = x.std(0).max()
            print(f'  thickness +-{tol}, {name:18s}: worst cell sigma {s:.3f}, 3 sigma {3 * s:.2f}; cells past 0.20 {(abs(x) > 0.2).mean():6.1%}; '
                  f'modules with a cell past 0.20 {(abs(x) > 0.2).any(1).mean():6.1%}, past 0.75 {(abs(x) > 0.75).any(1).mean():6.2%}; '
                  f'force {f.mean():.0f} +-{3 * f.std():.0f} N, length +-{3 * ln.std():.2f}')
    print('2 HEIGHTS: worst busbar gap in a module (limit 0.15)')
    top = rss(REP7, 0.02)
    cases = (('cells stood on the plate, +-0.5 cell and +-0.5 terminal', 0.5 / 3, 0.5 / 3),
             ('the simulation today (neighbours differ by sigma 0.04)', 0, 0.04 / sqrt(2)),
             (f'set from the terminal tops (sigma {top:.3f})', 0, top))
    for name, a, b in cases:
        for P in (0.04, 50.0):           # 0.04 N a joint: a loose bar's own weight (24 g over 6 joints)
            g = busbars(a, b, P)
            print(f'  {name:56s} {"pressed 50 N a joint" if P > 1 else "loose":21s}: median {np.median(g):.3f}, over 0.15 in {(g > 0.15).mean():6.1%}, over 0.30 in {(g > 0.30).mean():6.1%}')
    back, pull = SP.side_plates()
    print(f'  side plates: {pull:.1f} N/mm^2 each, the stack springs back {back:.3f} mm when the press opens (aluminium; steel {SP.side_plates(e=200e3)[0]:.3f})')
    print('3 CARRIER, WELD, CMC, COVER: offset + 3 sigma, across the line, at the worst point')
    def free(hx, *reps):
        return TCP[1] + hx * radians(TCP[2]) + 3 * sqrt(PALLET ** 2 + sum(r * r for r in reps)) + 3 * hx * radians(PALLET_YAW)
    cell_y = rss(xy * loop, PALLET)      # the cells against the pallet's pins: the S1 loop, and the pallet at S1
    pins = 2 * PIN_GAP                   # play at the pick and at the place
    print(f'  carrier to side plate   as is {free(166.5, REP4):.2f}   on pins {pins + CAL + 3 * rss(NEST, cell_y):.2f}   room 0.75')
    print(f'  weld aim                as is {free(154.0, REP25, SCANNER):.2f}   aimed from S3b, calibrated {CAL + 3 * rss(REP25, SCANNER, PALLET, PALLET, MEAS):.2f}   limit 0.25')
    along = CAL + 3 * rss(REP25, SCANNER, PALLET, PALLET)               # the beam along the line, at a busbar's end weld
    room = 13.5 - WA.SEAM_L - 0.18                                      # overlap less the seam, less a cell squeezed 0.18 off
    print(f'  a busbar may sit {room - 2 * along:.2f} mm off along the line before an aimed {WA.SEAM_L:.0f} mm seam runs off the copper (0.20 allowed today)')
    print(f'  CMC hole on its peg     as is {free(112.5, REP4):.2f}   on pins {2 * pins + 3 * rss(NEST, NEST):.2f}   room 0 before, 0.30 now')
    print(f'  cover corner            as is {free(177.5, REP4):.2f}   on pins {pins + CAL + 3 * rss(NEST, cell_y):.2f}   no limit set')


if __name__ == '__main__':
    main()
