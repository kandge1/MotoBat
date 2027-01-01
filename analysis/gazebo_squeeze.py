#!/usr/bin/python3
"""Can Gazebo squeeze the cell stack? Three ways of modelling the same press, measured. (1 Jan 2027)

    source /opt/ros/jazzy/setup.bash
    /usr/bin/python3 analysis/gazebo_squeeze.py [--steps 500] [--out data/press/gazebo.json]

Twelve 0.85 kg cells with random thickness errors, 11 pads, 3 kN from one end (module_spec.md 8, step 4),
headless, 1 ms steps, gravity on, friction 0.5 on the table; the press ramps up over 0.15 s and is damped, so
it closes gently. The right answer is known by hand, so each run is scored against it (stack_press.py). The
five runs go side by side, about a minute in all:

    contact_force     cells and pads are rigid boxes touching each other; the press pushes with 3 kN
    contact_position  the same boxes; the press is told to go to a POSITION 3 mm past where the stack is
                      solid, by a stiff position loop with a 20 kN limit (what a position-controlled gripper
                      does when it closes on a block: it keeps pushing until the limit)
    springs           no contacts along the stack: each pad is a spring joint between two cells; 3 kN

Printed per run: the error of the stack's final length against the hand answer (negative = the boxes
sank into each other), the worst overlap between neighbours, how far the cells still shake in the last
0.1 s, and how far any cell moved sideways or up (a popped stack).
"""
import argparse
import glob
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

for p in glob.glob('/opt/ros/jazzy/opt/*/lib/python'):
    sys.path.insert(0, p)

N, T, W, H, PAD, MASS, FORCE = 12, 0.0265, 0.148, 0.091, 0.0015, 0.85, 3000.0
RAM_KG, RAM_C, RAMP, TAIL, F_MAX = 50.0, 2.0e4, 0.15, 100, 2.0e4     # kg, N s/m, s, steps scored, N
K_PAD = 6.0e6          # N/m: 3 kN takes a pad from 2.0 to 1.5 mm (A, stack_press.py)
PAD_FREE = PAD + FORCE / K_PAD
MU = 0.5


def inertia(m, x, y, z):
    return (f'<inertial><mass>{m}</mass><inertia><ixx>{m*(y*y+z*z)/12:.3e}</ixx><iyy>{m*(x*x+z*z)/12:.3e}</iyy>'
            f'<izz>{m*(x*x+y*y)/12:.3e}</izz></inertia></inertial>')


def box(x, y, z, mu=MU):
    return (f'<collision name="c"><geometry><box><size>{x} {y} {z}</size></box></geometry><surface><friction><ode>'
            f'<mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>')


def world(kind, t, engine):
    """SDF of one run. t: the 12 real cell thicknesses (m)."""
    s = [f'''<?xml version="1.0"?><sdf version="1.9"><world name="w"><physics name="p" type="ignored">
<max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"><engine><filename>{engine}</filename></engine></plugin>
<model name="table"><static>true</static><pose>0.2 0 -0.05 0 0 0</pose><link name="l">{box(1.2, 0.4, 0.1)}</link></model>
<model name="wall"><static>true</static><pose>-0.01 0 0.05 0 0 0</pose><link name="l">{box(0.02, 0.2, 0.1)}</link></model>''']
    x = 0.0
    if kind == 'springs':
        s.append('<model name="stack"><pose>0 0 0.0465 0 0 0</pose>')
        for k in range(N):
            s.append(f'<link name="cell_{k}"><pose>{x + t[k]/2:.7f} 0 0 0 0 0</pose>{inertia(MASS, T, W, H)}</link>')
            x += t[k] + PAD_FREE
        s.append('<joint name="fix" type="fixed"><parent>world</parent><child>cell_0</child></joint>')
        for k in range(1, N):
            s.append(f'<joint name="pad_{k}" type="prismatic"><parent>cell_{k-1}</parent><child>cell_{k}</child><axis><xyz>1 0 0</xyz>'
                     f'<dynamics><damping>10000</damping><spring_reference>0</spring_reference><spring_stiffness>{K_PAD}</spring_stiffness>'
                     f'</dynamics><limit><lower>-0.0015</lower><upper>0.01</upper></limit></axis></joint>')
        s.append('</model>')
    else:
        for k in range(N):
            x += 0.0002
            s.append(f'<model name="cell_{k}"><pose>{x + t[k]/2:.7f} 0 {H/2} 0 0 0</pose><link name="l">{inertia(MASS, T, W, H)}{box(f"{t[k]:.7f}", W, H)}</link></model>')
            x += t[k]
            if k < N - 1:
                x += 0.0002
                s.append(f'<model name="pad_{k}"><pose>{x + PAD/2:.7f} 0 {H/2} 0 0 0</pose><link name="l">{inertia(0.02, PAD, W, H)}{box(PAD, W, H)}</link></model>')
                x += PAD
        s.append(f'<model name="ram"><pose>{x + 0.0005 + 0.02:.7f} 0 0.05 0 0 0</pose><link name="l"><gravity>false</gravity>{inertia(RAM_KG, 0.04, 0.1, 0.08)}{box(0.04, 0.1, 0.08)}</link>'
                 f'<link name="base"><pose>0.3 0 0 0 0 0</pose>{inertia(50, 0.1, 0.1, 0.1)}</link><joint name="bolt" type="fixed"><parent>world</parent><child>base</child></joint>'
                 f'<joint name="slide" type="prismatic"><parent>base</parent><child>l</child><axis><xyz>1 0 0</xyz></axis></joint></model>')
    s.append('</world></sdf>')
    return ''.join(s)


def run(kind, t, engine, steps):
    from gz.sim8 import Joint, Link, Model, TestFixture, World, world_entity
    path = Path(os.environ.get('TMPDIR', '/tmp')) / f'squeeze_{kind}_{os.getpid()}.sdf'
    path.write_text(world(kind, t, engine))
    fx = TestFixture(str(path))
    log = []
    solid = t.sum() + (N - 1) * PAD                 # the stack's length with nothing overlapping
    st = dict(x0=float(solid + 0.0002 * (2 * N - 1) + 0.0005))      # where the ram's face starts
    def names(ecm):
        w = World(world_entity(ecm))
        if kind == 'springs':
            m = Model(w.model_by_name(ecm, 'stack'))
            st['cells'] = [Link(m.link_by_name(ecm, f'cell_{k}')) for k in range(N)]
            st['tail'] = Joint(m.joint_by_name(ecm, f'pad_{N-1}'))
        else:
            st['cells'] = [Link(Model(w.model_by_name(ecm, f'cell_{k}')).link_by_name(ecm, 'l')) for k in range(N)]
            ram = Model(w.model_by_name(ecm, 'ram'))
            st['ram'], st['slide'] = Link(ram.link_by_name(ecm, 'l')), Joint(ram.joint_by_name(ecm, 'slide'))
            st['slide'].enable_position_check(ecm, True)
            st['slide'].enable_velocity_check(ecm, True)
        for c in st['cells']:
            c.enable_velocity_checks(ecm, True)
    def pre(info, ecm):
        if 'cells' not in st:
            names(ecm)
        st['n'] = st.get('n', 0) + 1
        ramp = min(1.0, st['n'] * 1e-3 / RAMP)
        if kind == 'springs':
            st['cells'][-1].add_world_force(ecm, V(-FORCE * ramp, 0, 0))
            return
        q, v = st['slide'].position(ecm), st['slide'].velocity(ecm)
        if not (q and v):
            return
        if kind == 'contact_force':
            f = -FORCE * ramp
        else:                                       # target 3 mm inside the solid stack
            f = st['f'] = float(np.clip(-2e7 * (st['x0'] + q[0] - (solid - 0.003)), -F_MAX * ramp, F_MAX))
        st['slide'].set_force(ecm, [f - RAM_C * v[0]])
    def post(info, ecm):
        p = [c.world_pose(ecm) for c in st['cells']]
        log.append([[q.pos().x(), q.pos().y(), q.pos().z()] for q in p])
    from gz.math7 import Vector3d as V
    fx.on_pre_update(pre)
    fx.on_post_update(post)
    fx.finalize()
    t0 = time.time()
    fx.server().run(True, steps, False)
    path.unlink()
    a = np.array(log)                               # steps x 12 x 3
    x = a[-1, :, 0]
    end = a[-TAIL:].mean(0)
    left = end[0, 0] - t[0] / 2
    length = end[-1, 0] + t[-1] / 2 - left
    gaps = np.diff(end[:, 0]) - (t[:-1] + t[1:]) / 2
    shake = np.ptp(a[-TAIL:, :, 0], axis=0).max()
    side = max(np.abs(end[:, 1]).max(), np.abs(end[:, 2] - a[0, :, 2]).max())
    return dict(kind=kind, engine=engine.split('-')[2], length_error_mm=float((length - solid) * 1e3), into_wall_mm=float(-left * 1e3),
                worst_overlap_mm=float(max(0.0, (PAD - gaps.min()) * 1e3)), shake_mm=float(shake * 1e3),
                moved_off_axis_mm=float(side * 1e3), press_force_N=float(abs(st.get('f', FORCE))), finite=bool(np.isfinite(x).all()),
                wall_s=time.time() - t0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--steps', type=int, default=500)
    ap.add_argument('--one', nargs=2, metavar=('KIND', 'ENGINE'), help=argparse.SUPPRESS)
    ap.add_argument('--out', type=Path, default=None)
    a = ap.parse_args()
    t = T + np.random.default_rng(3).normal(0, 0.5e-3 / 3, N)
    if a.one:
        print('RESULT ' + json.dumps(run(a.one[0], t, a.one[1], a.steps)))
        return
    import subprocess
    dart, bullet = 'gz-physics-dartsim-plugin', 'gz-physics-bullet-featherstone-plugin'
    rows = []
    runs = (('contact_force', dart), ('contact_force', bullet), ('contact_position', dart), ('contact_position', bullet), ('springs', dart))
    procs = [(k, e, subprocess.Popen([sys.executable, __file__, '--one', k, e, '--steps', str(a.steps)], stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True)) for k, e in runs]
    print(f'{"run":18s}{"engine":10s}{"length error":>13s}{"overlap":>10s}{"shake":>9s}{"off axis":>10s}{"press force":>13s}{"wall":>7s}   (mm, N, s)', flush=True)
    for kind, eng, p in procs:
        try:
            text, _ = p.communicate(timeout=100)
        except subprocess.TimeoutExpired:
            p.kill()
            text, _ = p.communicate()
        line = [x for x in text.splitlines() if x.startswith('RESULT ')]
        if not line:
            print(f'{kind:18s}{eng.split("-")[2]:10s}no result (exit {p.returncode}): {text.strip().splitlines()[-1:]}', flush=True)
            rows.append(dict(kind=kind, engine=eng, exit=p.returncode))
            continue
        r = json.loads(line[0][7:])
        rows.append(r)
        print(f'{r["kind"]:18s}{r["engine"]:10s}{r["length_error_mm"]:13.4f}{r["worst_overlap_mm"]:10.4f}{r["shake_mm"]:9.4f}{r["moved_off_axis_mm"]:10.4f}{r["press_force_N"]:13.0f}{r["wall_s"]:7.1f}', flush=True)
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(rows, indent=1))


if __name__ == '__main__':
    main()
