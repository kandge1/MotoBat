"""The GP25's laser head as Yaskawa mounts it, measured from three drawings in its manual. (1 Jan 2027)

    ~/motobat/venv/bin/python analysis/scanner_head.py

Until now line_tools.xacro had the MOTOPAC-RL2D head as a 200 x 250 x 250 mm box straight out of the flange, beam along
the flange axis. The package's manual (Yaskawa HW2480285, motoman.com document 194166-1CD) gives the real size, 220 (W) x
176 (D) x 290.5 (H) mm, the work distance, 329.5 mm from the edge of the protective glass holder, and the masses, 15.8 kg
+ 2.5 kg air knife. It prints no mounting dimensions. But it draws the head on the flange from three sides (pages 2-4,
2-6, 2-8): beside the flange, on a bracket, with the beam at an angle to the flange axis.

How drawings give millimetres. Each drawing is a parallel view: turn the head in space, drop its depth, multiply by a
scale. That is six numbers per drawing (three angles, a scale, a place on the paper). A corner seen in two drawings has
three unknowns in space and gives four numbers on paper. So with enough shared corners everything follows from a
least-squares fit, as a surveyor does it from photos. The scale comes from sizes that are printed: the head's W and D
(its lowest plate), and the GP25 flange's bolt circle (56 mm, 8 x M4, Yaskawa GP25 data sheet).

Checks that could fail: what is left over in the fit (pixels); the bolt circle and the head's W and D, each left out in
turn; and the hole in the air knife, which the beam has to pass: nothing in the fit puts it on the beam.

Points read by eye at 450 dpi, +-3 pixels = +-0.7 mm. The manual is not in the repository.
Axes here: h down the beam, d towards the robot (the flange side), w = d x h... across; origin = middle of the protective glass.
"""
import math
import os

os.environ.setdefault('OMP_NUM_THREADS', '1')        # small matrices: more threads only get in each other's way
import numpy as np  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

W, D, WORK, BOLT_D = 220.0, 176.0, 329.5, 56.0       # mm (S: manual table 1-2; GP25 data sheet)
MASS = dict(head=15.8, knife=2.5)                    # kg (S)

SEEN = {  # page -> point -> pixel. a, b, c: corners of the lowest wide plate (W x D); glass, knife: middles of the two holes the
          # beam passes; e1..e6: screw holes in the edges of the bracket's two cheeks; q1, q2: holes in one cheek;
          # top, top_d, top_w: corners of the housing's top; ka, kb, kc: corners of the air-knife's wide plate; tap: its air tap's end
    20: dict(a=(2113, 1238), b=(1756, 1882), c=(2796, 1538), glass=(2063, 1754), knife=(2417, 2033), e1=(1333, 2048), e2=(1453, 1992),
             e3=(1573, 1893), e4=(1765, 2240), e5=(1883, 2183), e6=(2003, 2085), q1=(1270, 1835), q2=(1270, 1993),
             top=(1540, 825), top_d=(1205, 1400), ka=(2348, 1622), kb=(2100, 2060), kc=(2787, 1815), tap=(2755, 2203)),
    22: dict(a=(1130, 2662), b=(1765, 2298), glass=(1458, 2202), knife=(1005, 1951), e1=(2473, 2170), e2=(2297, 2185), e3=(2115, 2228),
             e4=(2343, 1658), e5=(2170, 1677), e6=(1985, 1720), q1=(2514, 2336), q2=(2538, 2229),
             ka=(862, 2355), kb=(1320, 2092), kc=(732, 1838), tap=(811, 1595)),
    24: dict(a=(1600, 2993), b=(947, 2760), c=(2172, 2558), top=(1563, 1930), top_d=(988, 1715), top_w=(2131, 1520), base=(1563, 2835),
             ka=(1455, 3507), kb=(980, 3333), kc=(1827, 3222)),
}
BOLTS = [(945, 2155), (1012, 2183), (1060, 2262), (1060, 2342), (1013, 2377), (945, 2347), (900, 2270), (900, 2190)]   # page 20, on the robot's flange, clockwise
SCREW = np.subtract((1512, 2138), (1013, 2377))      # page 20: from a bolt hole to the same hole in the bracket
BRACKET_T = 9.0                                      # mm, the bracket's plate (page 20, +-2)
NAMES = [n for n in SEEN[20] if n not in 'abc'] + ['top_w', 'base']


def unpack(x):
    views = {p: x[6 * i:6 * i + 6] for i, p in enumerate(SEEN)}
    P = dict(zip(NAMES, x[18:18 + 3 * len(NAMES)].reshape(-1, 3)))
    a, wd, tilt, turn = x[18 + 3 * len(NAMES):][:3], x[-7:-5], x[-5], x[-4]          # x[-8]: the bolt circle, when it is left out
    P.update(a=a, b=a + [0, wd[1], 0], c=a + [wd[0], 0, 0], flange=x[-3:])           # points as (w, d, h)
    return views, P, wd, tilt, turn


def paper(v, p):
    return v[3] * (Rotation.from_rotvec(v[:3]).as_matrix() @ np.asarray(p).T)[:2].T + v[4:6]


def axes(tilt):
    """(w, u, t): t = the flange axis, out of the robot, tilted `tilt` from the beam in the d-h plane; u across it in that plane."""
    c, s = math.cos(tilt), math.sin(tilt)
    return np.array([1.0, 0, 0]), np.array([0, c, s]), np.array([0, -s, c])


def circle(P, tilt, turn, d):
    """The eight holes on the bracket's inner face, in the order of BOLTS."""
    w, u, _ = axes(tilt)
    f = turn + np.radians(45.0) * np.arange(8)
    return P['flange'] + d / 2 * (np.cos(f)[:, None] * w + np.sin(f)[:, None] * u)


def residuals(x, use):
    views, P, wd, tilt, turn = unpack(x)
    r = [(paper(views[p], P[n]) - q) / 3.0 for p, pts in SEEN.items() for n, q in pts.items()]
    d = BOLT_D if 'bolts' in use else x[-8]
    r.append(((paper(views[20], circle(P, tilt, turn, d)) - SCREW - BOLTS) / 3.0).ravel())
    r.append(np.array([wd[0] - W, wd[1] - D]) / 1.0 if 'box' in use else np.zeros(2))
    r.append(P['glass'] * 1e3)                                                     # the origin
    # the bracket is a straight part (1 mm): its cheeks are flat, parallel and square to its plate, and the flange is midway between them
    w, u, t = axes(tilt)
    across = [P[b] - P[a] for a, b in (('e1', 'e4'), ('e2', 'e5'), ('e3', 'e6'))]
    r += [np.array([v @ u, v @ t]) for v in across] + [np.diff([v @ w for v in across])]
    r += [np.array([v @ w, v @ n]) for v, n in ((P['e2'] - P['e1'], u), (P['e5'] - P['e4'], u), (P['q2'] - P['q1'], t))]
    r.append([*(P['top_d'] - P['top'])[[0, 2]], *(P['top_w'] - P['top'])[1:], *(P['base'] - P['top'])[:2]])       # the housing is square
    r.append([P['flange'] @ w - (P['e1'] + P['e4']) @ w / 2])
    return np.concatenate([np.ravel(v) for v in r])


def start():
    """Rough cameras from the drawn directions of w, d, h (read off the same drawings), rough points from two of them."""
    dirs = {20: [(3.0, 1.33), (-2.07, 3.67), (2.13, 1.67)], 22: [(-.95, -3.8), (3.5, -2.05), (-2.2, -1.25)], 24: [(2.6, -1.95), (-3.3, -1.18), (0.0, 3.4)]}
    x, cams = [], {}
    for p, d in dirs.items():
        M = np.array(d, float).T
        s = np.mean(np.linalg.norm(M, axis=1))
        r1, r2 = M / np.linalg.norm(M, axis=1)[:, None]
        R = np.array([r1, r2, np.cross(r1, r2)])
        U, _, V = np.linalg.svd(R)
        R = U @ np.diag([1, 1, np.linalg.det(U @ V)]) @ V
        off = np.array(SEEN[p]['glass']) if 'glass' in SEEN[p] else np.array(SEEN[p]['a']) - s * (R @ [-80, -125, 10.0])[:2]
        cams[p] = (R, s, off)
        x += [*Rotation.from_matrix(R).as_rotvec(), s, *off]
    def two(n):
        seen = [p for p in SEEN if n in SEEN[p]]
        A = np.vstack([cams[p][1] * cams[p][0][:2] for p in seen])
        return np.linalg.lstsq(A, np.concatenate([np.subtract(SEEN[p][n], cams[p][2]) for p in seen]), rcond=None)[0]
    for n in NAMES:
        x += list(two(n))
    flange = (two('e1') + two('e4')) / 2 + [0, 60, -40]
    return np.array([*x, *two('a'), 50.0, W, D, math.radians(45), math.radians(-112.5), *flange])


def fit(use, tilt=None):
    x = start()
    free = np.ones(len(x), bool)
    if tilt is not None:
        x[-5], free[-5] = math.radians(tilt), False
    def f(y):
        z = x.copy()
        z[free] = y
        return residuals(z, use)
    s = least_squares(f, x[free], max_nfev=200)
    s.y, s.x = s.x, x.copy()
    s.x[free] = s.y
    return s


def result(s):
    """What the robot needs to know: the tilt and the focus from tool0, mm along (w, u, t)."""
    _, P, _, tilt, _ = unpack(s.x)
    R = np.array(axes(tilt))
    f = P['flange'] - BRACKET_T * R[2]
    return math.degrees(tilt), R @ (np.array([0, 0, WORK]) - f), f


N_READ = 2 * (sum(len(v) for v in SEEN.values()) + len(BOLTS))


def main():
    s = fit({'bolts', 'box'})
    views, P, wd, tilt, turn = unpack(s.x)
    px = s.fun[:N_READ] * 3
    print(f'fit: {N_READ} readings, left over {np.sqrt(np.mean(px ** 2)):.1f} px rms, worst {np.abs(px).max():.1f} px; scales {", ".join(f"{v[3]:.3f}" for v in views.values())} px/mm')
    for n, p in P.items():
        print(f'  {n:7s} w {p[0]:+7.1f}  d {p[1]:+7.1f}  h {p[2]:+7.1f}')
    a, focus, f = result(s)
    print(f'housing {P["top_w"][0] - P["top"][0]:.0f} (w) x {P["top_d"][1] - P["top"][1]:.0f} (d) x {P["base"][2] - P["top"][2]:.0f} (h) mm')
    print(f'the flange axis is {a:.1f} deg from the beam; tool0 at w {f[0]:+.1f}, d {f[1]:+.1f}, h {f[2]:+.1f} from the protective glass')
    print(f'focus from tool0: {focus[2]:.1f} mm along the flange axis, {focus[1]:.1f} across it, {focus[0]:.1f} sideways')
    print(f'the air knife\'s hole is {np.hypot(*P["knife"][:2]):.1f} mm off the beam, {P["knife"][2]:.0f} mm below the glass')
    sh = paper(views[22], circle(P, tilt, turn, BOLT_D))
    print('bolts as page 22 should show them:', [tuple(int(round(float(c))) for c in q) for q in sh])
    s45 = fit({'bolts', 'box'}, 45.0)
    _, f45, _ = result(s45)
    print(f'with the tilt held at 45 deg: focus {f45.round(1)}, left over {np.sqrt(np.mean((s45.fun[:N_READ] * 3) ** 2)):.1f} px rms   <- used in line_tools.xacro, rounded to 1 mm')
    for n, p in unpack(s45.x)[1].items():
        print(f'  {n:7s} w {p[0]:+7.1f}  d {p[1]:+7.1f}  h {p[2]:+7.1f}')
    for left_out in ('bolts', 'box'):
        s2 = fit({'bolts', 'box'} - {left_out})
        a2, f2, _ = result(s2)
        print(f'without the {left_out}: tilt {a2:.1f}, focus {f2.round(1)}; ' + (f'bolt circle {abs(s2.x[-8]):.1f} mm (data sheet {BOLT_D:g})' if left_out == 'bolts' else
              f'W {s2.x[-7]:.1f}, D {s2.x[-6]:.1f} mm (manual {W:g}, {D:g})'))


if __name__ == '__main__':
    main()
