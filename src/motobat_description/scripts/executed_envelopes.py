#!/usr/bin/python3
"""Envelopes from what the arms really did: recorded joint states swept through the line model. (refine pass, 29 Nov)

    record_joint_states.py while line_cycle.py runs  ->  data/layout/executed.npz
    executed_envelopes.py [--executed data/layout/executed.npz] [--urdf line.urdf]

3.0 spaced the stations by envelopes of each floor robot's task sequence flown as straight joint
moves (layout_check.py), and the HC10DT's by 2.5's base-A plan. The line now runs real MoveIt
motion (Pilz PTP / LIN with OMPL fallbacks) and the chosen 2.9 plan, so this sweeps the recorded
states instead:
  geometry   everything rigidly or kinematically below each arm's joint 1 in the FULL line model
             (motobat_line.urdf.xacro): vendor link meshes, the tool and sensor-flange boxes; plus
             the largest part the station carries, hung under its TCP the whole time (conservative):
             S1 an end plate's height with a cell's footprint, S4a the carrier, S5 the cover.
  reported   per station, its world box; along the line, the gap between neighbouring envelopes at
             the URDF's stops (need >= 0.10 m, layout_check ASSUMED['clearance']), gates included;
             and the nearest approach of each arm to every fixture box of the line that is not its own
             (another station's frame, a gate, the enclosure), which no station's MoveIt scene contains
             (OWN_SCENE: S1's scene carries S1b's enclosure, so that pair is the planner's job, not this).
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory
from urdf_parser_py.urdf import URDF

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import derive_opw as D  # noqa: E402
import layout_check as LC  # noqa: E402
import line_envelope as L  # noqa: E402

ORDER = ['s1', 's1b', 'gate_s2', 's3a', 's4a', 'gate_s3b', 's3b', 's4b', 'gate_s3c', 's3c', 's5']
CARRIED = {'s1': ('s1_tcp', (0.0265, 0.148, 0.101)), 's4a': ('s4a_tcp', (0.333, 0.146, 0.003)),
           's5': ('s5_tcp', (0.355, 0.151, 0.002))}
J6 = ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')
# fixtures a station's own MoveIt scene carries beyond its prefixed ones: its planner checks them, with
# the part it really holds (placer_station.urdf.xacro includes S1b's enclosure)
OWN_SCENE = {'s1': ('s1b_',)}


def T_of(o):
    M = np.eye(4)
    if o is not None:
        M[:3, :3] = D.rpy(*(o.rpy or [0, 0, 0]))
        M[:3, 3] = o.xyz or [0, 0, 0]
    return M


def rot(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


class Arm:
    """One station's moving subtree (below <st>_joint_1_s) as point clouds in their link frames."""

    def __init__(self, robot, st):
        self.st = st
        children = {}
        for j in robot.joints:
            children.setdefault(j.parent, []).append(j)
        links = {l.name: l for l in robot.links}
        self.root = f'{st}_base_link'
        self.order = []                                     # joints in tree order from base_link
        todo = [self.root]
        while todo:
            p = todo.pop()
            for j in children.get(p, []):
                self.order.append(j)
                todo.append(j.child)
        below = set()
        started = False
        for j in self.order:                               # every link below joint 1
            if j.name == f'{st}_joint_1_s':
                started = True
            if started:
                below.add(j.child)
        self.clouds = {}
        for name in below:
            pts = []
            for c in links[name].collisions or []:
                g, Tc = c.geometry, T_of(c.origin)
                if hasattr(g, 'size'):
                    v = L.box_corners(np.zeros(3), g.size)
                elif hasattr(g, 'filename'):
                    pkg, rel = g.filename[len('package://'):].split('/', 1)
                    v = L.read_stl(Path(get_package_share_directory(pkg)) / rel)[::4]
                    if getattr(g, 'scale', None):
                        v = v * np.asarray(g.scale)
                else:
                    continue
                pts.append(v @ Tc[:3, :3].T + Tc[:3, 3])
            if pts:
                self.clouds[name] = np.vstack(pts)
        if st in CARRIED:
            tip, (sx, sy, sz) = CARRIED[st]
            self.clouds.setdefault(tip, np.zeros((0, 3)))
            self.clouds[tip] = np.vstack([self.clouds[tip], L.box_corners(np.array([0, 0, sz / 2]), (sx, sy, sz))])
        # world -> base_link (fixed)
        parent = {j.child: j for j in robot.joints}
        T, link = np.eye(4), self.root
        while link in parent:
            T = T_of(parent[link].origin) @ T
            link = parent[link].parent
        self.T_base = T

    def points(self, q):
        qd = {f'{self.st}_joint_{j}': v for j, v in zip(J6, q)}
        frames = {self.root: self.T_base}
        for j in self.order:
            M = frames[j.parent] @ T_of(j.origin)
            if j.type in ('revolute', 'continuous'):
                R = np.eye(4)
                R[:3, :3] = rot(j.axis, qd.get(j.name, 0.0))
                M = M @ R
            frames[j.child] = M
        return np.vstack([c @ frames[n][:3, :3].T + frames[n][:3, 3] for n, c in self.clouds.items()])


def expand(xacro_args=()):
    xacro_in = Path(get_package_share_directory('motobat_description')) / 'urdf/motobat_line.urdf.xacro'
    f = tempfile.NamedTemporaryFile(suffix='.urdf', delete=False)
    subprocess.run(['xacro', str(xacro_in), *xacro_args, '-o', f.name], check=True)
    return f.name


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--executed', type=Path, default=L.REPO / 'data/layout/executed.npz')
    ap.add_argument('--urdf', help='an expanded line URDF (default: expand motobat_line.urdf.xacro)')
    ap.add_argument('--every', type=int, default=3, help='sweep every n-th recorded state')
    a = ap.parse_args()
    path = a.urdf or expand()
    robot = URDF.from_xml_file(path)
    boxes, mounts = LC.urdf_fixtures_and_mounts(path)
    data = np.load(a.executed)
    clearance = LC.ASSUMED['clearance']
    env, near = {}, {}
    for st in ('s1', 's3a', 's3b', 's3c', 's4a', 's4b', 's5'):
        q = data[f'{st}_q'][::a.every]
        if not len(q):
            print(f'{st}: no recorded states')
            continue
        arm = Arm(robot, st)
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        own = (f'{st}_',) + OWN_SCENE.get(st, ())
        for qi in q:
            P = arm.points(qi)
            lo, hi = np.minimum(lo, P.min(0)), np.maximum(hi, P.max(0))
            for b, (blo, bhi) in boxes.items():
                if b.startswith(own) or b == 'conveyor':
                    continue                                   # its own fixtures: its MoveIt scene has them
                if np.any(P.max(0) < blo - 0.3) or np.any(P.min(0) > bhi + 0.3):
                    continue
                dmin = float(LC.box_distance(P, np.asarray(blo), np.asarray(bhi)).min())
                if dmin < near.get((st, b), np.inf):
                    near[(st, b)] = dmin
        env[st] = (lo, hi, len(q))
    print(f'executed envelopes ({a.executed}; every {a.every} recorded state, joints that moved):')
    print('| station | states | x (along the line) | y | z |')
    print('|---|---|---|---|---|')
    for st, (lo, hi, n) in env.items():
        print(f'| {st} | {n} | {lo[0]:.3f} .. {hi[0]:.3f} | {lo[1]:.3f} .. {hi[1]:.3f} | {lo[2]:.3f} .. {hi[2]:.3f} |')
    # neighbours along the line: arms and gates (a gate's beam box)
    gates = {b: (lo_, hi_) for b, (lo_, hi_) in boxes.items() if b.endswith('gate_beam')}
    items = [(st, env[st][0][0], env[st][1][0]) for st in env] + [(g, lo_[0], hi_[0]) for g, (lo_, hi_) in gates.items()]
    items.sort(key=lambda t: (t[1] + t[2]) / 2)
    print(f'\nalong the line, gaps between neighbouring envelopes (need >= {clearance:.2f} m):')
    bad = 0
    for (n0, _, h0), (n1, l1, _) in zip(items[:-1], items[1:]):
        gap = l1 - h0
        planned = any(n1.startswith(p) for p in OWN_SCENE.get(n0, ())) or any(n0.startswith(p) for p in OWN_SCENE.get(n1, ()))
        ok = gap >= clearance - 1e-6
        bad += not ok and not planned
        tag = 'ok' if ok else f'in {n0 if n0 in OWN_SCENE else n1}\'s MoveIt scene: collision-checked by its planner' if planned else 'TOO CLOSE'
        print(f'  {n0:14s} -> {n1:14s} {gap:6.3f} m  {tag}')
    print('\nnearest approach to another station\'s fixtures (< 0.15 m):')
    hits = 0
    for (st, b), d in sorted(near.items(), key=lambda kv: kv[1]):
        if d < 0.15:
            hits += d <= 0
            print(f'  {st:4s} -> {b:24s} {d * 1e3:7.1f} mm  {"COLLIDES" if d <= 0 else ""}')
    print(f'\n{"PASS" if not bad and not hits else "FAIL"}: {bad} gaps too small, {hits} collisions')


if __name__ == '__main__':
    main()
