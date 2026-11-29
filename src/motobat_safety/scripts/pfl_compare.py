#!/usr/bin/python3
"""Power and force limiting at the HC10DT cells, against speed and separation monitoring. (refine pass, 29 Nov)

    pfl_compare.py [--out data/safety/pfl.json]          (numpy; reads the line run's data/line/cycle.json)

The HC10DT is built for PFL (ISO/TS 15066 §5.5.5): no fence, a person may touch it, and the energy
of a contact is kept below what the touched body region tolerates. The speed that keeps it there,
ISO/TS 15066 eq. A.6 as Svarny et al. state it (arXiv 2009.01036v3, 2021, §II-A, read 29 Nov):

    v <= F_max / sqrt(k) * sqrt(1/m_R + 1/m_H)

with m_R = M/2 + m_L (half the moving mass plus the payload, TS 15066's approximation) and, for a
body part that is clamped (constrained), 1/m_H ~ 0. The paper's numbers (same source) for the
back of the (non-dominant) hand: F_max 140 N quasi-static (clamping), 280 N transient (the first
0.5 s), k = 75 000 N/m. (Check: its UR10e, M = 30 kg, gives 0.13 m/s, as the paper says.) Only
the hand is sourced here; other body regions are in ISO/TS 15066 Annex A, which iso.org does not
let us read, so they are not used. The hand is the region an operator reaching into an inspection
cell presents first.

HC10DT: 48 kg (S); moving mass M = 48 - base_link 6.8 = 41.2 kg (links split by uniform density
from the vendor meshes, A; hc10dt_inertials.py), payload m_L = 2.7 kg (the sensor flange, 2.3).

Method: each stage's real flight (the trajectory the line flies: line_demo.build, the plan's
capture times) is re-timed so that NO point of the arm moves faster than the PFL speed: every
segment between consecutive trajectory points is stretched to max(dt, largest displacement of
any point / v_PFL), the points being the vendor collision meshes of every link and the corners of
the flange's sensor boxes, in 3D. Uniform full-speed magnitude: conservative (A.6 is about the
speed toward the body). Cases: clamping everywhere (140 N: the cell's module and pallet are below
the arm, a hand on them can be pinned) and transient everywhere (280 N). Then the line: the three
S3 job times replaced in line_model's replay (other stations as measured in data/line/cycle.json).
"""
import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory
from urdf_parser_py.urdf import URDF

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / 'src/motobat_description/scripts'))
sys.path.insert(0, str(REPO / 'src/motobat_bringup/scripts'))
sys.path.insert(0, str(REPO / 'src/motobat_coordination/scripts'))
import derive_opw as D  # noqa: E402
import line_envelope as L  # noqa: E402
import line_demo as LD  # noqa: E402
import line_model as M  # noqa: E402

REACH = REPO / 'data/reach/p29_s1_fixed_band/reach.json'   # as station_server.py flies it
F_QS, F_TR, K_HAND = 140.0, 280.0, 75000.0      # N, N, N/m (back of hand; S via Svarny et al.)
MASS_TOTAL, MASS_BASE, PAYLOAD = 48.0, 6.766, 2.7
STAGES = {'s3a': 'pre_busbar', 's3b': 'pre_weld', 's3c': 'post_weld'}


def v_pfl(F, m_R, k=K_HAND, m_H=math.inf):
    return F / math.sqrt(k) * math.sqrt(1.0 / m_R + (0.0 if math.isinf(m_H) else 1.0 / m_H))


def flange_corners():
    """Corners of every collision box rigidly below s3a_tool0 in the line model, in the tool0 frame."""
    xacro_in = Path(get_package_share_directory('motobat_description')) / 'urdf/motobat_line.urdf.xacro'
    with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
        subprocess.run(['xacro', str(xacro_in), '-o', f.name], check=True)
        robot = URDF.from_xml_file(f.name)
    children = {}
    for j in robot.joints:
        children.setdefault(j.parent, []).append(j)

    def T(o):
        M4 = np.eye(4)
        if o is not None:
            M4[:3, :3] = D.rpy(*(o.rpy or [0, 0, 0]))
            M4[:3, 3] = o.xyz or [0, 0, 0]
        return M4
    links = {l.name: l for l in robot.links}
    out, todo = [], [('s3a_tool0', np.eye(4))]
    while todo:
        name, Tl = todo.pop()
        for c in links[name].collisions or []:
            g = c.geometry
            if hasattr(g, 'size'):
                corners = L.box_corners(np.zeros(3), g.size)
                Tc = Tl @ T(c.origin)
                out.append(corners @ Tc[:3, :3].T + Tc[:3, 3])
        for j in children.get(name, []):
            if j.type == 'fixed':
                todo.append((j.child, Tl @ T(j.origin)))
    return np.vstack(out)


def points_fn():
    macro = D.VENDOR / D.ARMS['hc10dt'][0]
    u = D.Urdf(macro)
    meshes = {n: v[::25] for n, v in L.link_meshes(macro).items()}
    tool = flange_corners()

    def pts(q):
        fr = L.link_frames(u, q)
        p0, R0 = fr['tool0']
        return np.vstack([v @ fr[n][1].T + fr[n][0] for n, v in meshes.items() if n in fr] + [tool @ R0.T + p0])
    return pts


def retime(pts, pfn, cap):
    """New total time with every segment stretched so no arm point exceeds cap (m/s); and the plan's
    peak point speed."""
    t_new, peak = 0.0, 0.0
    prev = pfn(pts[0][0])
    for (q, t), (_, t0) in zip(pts[1:], pts[:-1]):
        cur = pfn(q)
        disp = float(np.max(np.linalg.norm(cur - prev, axis=1)))
        dt = max(t - t0, 1e-9)
        peak = max(peak, disp / dt)
        t_new += max(dt, disp / cap) if disp > 0 else dt
        prev = cur
    return t_new, peak


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', type=Path, default=REPO / 'data/safety/pfl.json')
    ap.add_argument('--cycle', type=Path, default=REPO / 'data/line/cycle.json')
    a = ap.parse_args()
    M_move = MASS_TOTAL - MASS_BASE
    m_R = M_move / 2 + PAYLOAD
    caps = {'clamping, 140 N': v_pfl(F_QS, m_R), 'transient, 280 N': v_pfl(F_TR, m_R)}
    print(f'check (Svarny et al., UR10e M 30 kg, clamping): {v_pfl(F_QS, 15.0):.3f} m/s (paper: 0.13)')
    print(f'HC10DT: M {M_move:.1f} kg moving, payload {PAYLOAD} kg -> m_R = M/2 + m_L = {m_R:.1f} kg; PFL speed, back of hand: '
          + ', '.join(f'{k} {v:.3f} m/s' for k, v in caps.items()))
    r = json.loads(REACH.read_text())['results'][0]
    views = {v['id']: v for v in r['views']}
    pfn = points_fn()
    rows, s3 = [], {k: {} for k in caps}
    print('| cell | stage | as planned (SSM) | peak arm-point speed | PFL, clamping | PFL, transient |')
    print('|---|---|---|---|---|---|')
    for st, stage in STAGES.items():
        pts, wins, _ = LD.build(r['sequences'][stage], views, r['home'], r['home'], snap_dwell=None)
        t_home = pts[1][1]
        pts = [(q, t - t_home) for q, t in pts[1:]]          # starts at home, as on the line
        base = pts[-1][1]
        res = {k: retime(pts, pfn, v) for k, v in caps.items()}
        peak = next(iter(res.values()))[1]
        row = dict(cell=st, stage=stage, planned_s=base, peak_point_speed=peak, **{k: v[0] for k, v in res.items()})
        rows.append(row)
        for k in caps:
            s3[k][st] = res[k][0]
        print(f'| {st} | {stage} | {base:.1f} s | {peak:.2f} m/s | {res["clamping, 140 N"][0]:.1f} s | {res["transient, 280 N"][0]:.1f} s |')
    out = dict(m_R=m_R, caps=caps, stages=rows, line={})
    if a.cycle.exists():
        c = json.loads(a.cycle.read_text())
        stops, gates, job = [tuple(s) for s in c['stops']], c['gates'], dict(c['machine_job_s'])
        line, ev = M.replay(stops, gates, job, 12)
        base_cycle = M.summary(line, ev, warmup=3)['cycle_s']
        print(f'\nline cycle (18 m/min, 59 s takt): SSM (plans as flown) {base_cycle:.1f} s', end='')
        out['line']['ssm'] = base_cycle
        for k in caps:
            j = dict(job, **s3[k])
            line, ev = M.replay(stops, gates, j, 12)
            cyc = M.summary(line, ev, warmup=3)['cycle_s']
            out['line'][k] = cyc
            print(f'; PFL {k}: {cyc:.1f} s ({cyc / 59.0:.1f} x takt)', end='')
        print()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
