#!/usr/bin/python3
"""Acceptance check for Station 4b (GP25 + MOTOPAC-RL2D) through move_group. (task 3.3b)

    ros2 launch motobat_gp25_moveit_config demo.launch.py use_rviz:=false
    ros2 run motobat_gp25_moveit_config welder_check.py

The module arrives pre-weld (busbar carrier and busbars on, no CMC; the same boxes gp4_check.py
builds for S5), inside the laser enclosure. The GP25 then makes the 24 weld holds: the scanner's
focus on each terminal's seams (x = (k - 5.5) * 28 mm, y = +-57.5 mm, 102.7 mm above the pallet
datum), in a snake (one terminal row out, the other back). The arm holds still while the scanner
draws the seam (project_plan.md §4A.7), so each hold is: Pilz PTP (Yaskawa MOVJ) to the focus pose,
then a dwell. The scanner keeps one orientation throughout (beam down, yaw 90 deg): its field is round, so only the arm's convenience picks the yaw. A PTP whose straight
joint path is blocked falls back to OMPL, counted. Every planned point is re-checked with
/check_state_validity; every hold must end within 1 mm / 0.1 deg (the scanner's field is 25 mm
across, so the arm's hold accuracy is not the limit: the scanner's own +-30 um is, S).

Cycle: motion (accelerations A) + 24 dwells of DWELL_S (A: two 12 mm seams per terminal at
defectgen's assumed 100 mm/s, weld_process.weld_speed; Kaiser 2020's two-pass spiral took ~0.5 s,
reported as the sensitivity).

Also printed: the static wrist-load check against the GP25 data sheet (S: Yaskawa DS-873, Jan 2021:
allowable moment R/B 52 N.m, T 32 N.m; moment of inertia R/B 2.3, T 1.2 kg.m^2) for the 18.3 kg
package (S: MOTOPAC manual, head 15.8 + air knife 2.5 kg). Its centre of mass is not published. 1 Jan 2027: taken from
where the parts sit in Yaskawa's drawings (analysis/scanner_head.py), each with its mass in its middle (A), for the worst
wrist pose and for the poses it welds in. The head hangs beside the flange, so it loads the T axis too.
"""
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'motobat_gp7_moveit_config' / 'scripts'))
sys.path.insert(0, str(HERE.parents[1] / 'motobat_gp4_moveit_config' / 'scripts'))
import placer_check as P  # noqa: E402
import gp4_check as G4  # noqa: E402

JOINTS = [f's4b_joint_{j}' for j in ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')]
HOME = [0.1111, -0.5300, -0.2587, 0.0899, -1.0615, -0.1226]
YAW = math.pi / 2                    # the head points away from the robot, straight across the line
DWELL_S, DWELL_SENS_S = 0.25, 0.5    # A, and the sensitivity
PIN_H = 0.114                        # m: the pallet pins' tops are inside the press plate's bushes (plate underside 115)
WELD_Z = 0.1027                      # weld surface above the pallet datum (CAD)

PARTS = {  # kg, middle and size (m). beam: in the beam's frame, from the protective glass; flange: in tool0. 15.8 + 2.5 kg are S, the split is A
    'housing': (14.3, 'beam', (0.028, -0.0565, -0.165), (0.156, 0.214, 0.233)),
    'air knife': (2.5, 'beam', (0.015, -0.015, 0.090), (0.13, 0.14, 0.17)),
    'bracket': (1.5, 'flange', (0.0, 0.0, 0.060), (0.095, 0.152, 0.120))}
C4 = 0.100                           # m, B-axis (wrist centre) to flange: derive_opw.py gp25
LIMITS = dict(R=(52.0, 2.3), B=(52.0, 2.3), T=(32.0, 1.2))   # N.m, kg.m^2 (S: DS-873)


def wrist_load():
    """(kg, centre of mass in tool0, rows): per axis the gravity moment in the worst wrist pose, the one with the beam
    straight down (every weld), and the moment of inertia, each with its limit."""
    A = P.LC.ASSUMED
    tcp, R = np.array(A['scanner_tcp']), P.LC.D.rpy(0, A['scanner_tilt'], 0)
    glass = tcp - A['work'] * R[:, 2]
    wrist = np.array([0, 0, -C4])                        # where the R, B and T axes meet, in tool0
    m_all, mc, I = 0.0, np.zeros(3), np.zeros((3, 3))
    for m, frame, c, size in PARTS.values():
        Rp, p = (R, glass + R @ np.array(c)) if frame == 'beam' else (np.eye(3), np.array(c))
        a, b, h = size
        d = p - wrist
        I += Rp @ np.diag([b * b + h * h, a * a + h * h, a * a + b * b]) @ Rp.T * m / 12 + m * (d @ d * np.eye(3) - np.outer(d, d))
        m_all, mc = m_all + m, mc + m * p
    com = mc / m_all
    r, g = com - wrist, m_all * 9.81
    down = R[:, 2]                                       # gravity in tool0 while welding
    weld = np.cross(r, down) * g
    rows = []
    for ax, (m_lim, i_lim) in LIMITS.items():
        if ax == 'T':
            rows.append((ax, g * math.hypot(r[0], r[1]), abs(weld[2]), m_lim, I[2, 2], i_lim))
        else:                                            # B lies across T; R, in its worst pose, too
            rows.append((ax, g * np.linalg.norm(r), g * np.linalg.norm(np.cross(r, down)), m_lim, np.linalg.eigvalsh(I).max(), i_lim))
    return m_all, com, rows


HOLDS = [(k, +1) for k in range(12)] + [(k, -1) for k in reversed(range(12))]   # a snake: one row out, one back


def run_welds(n, x0, top, dwell_s=DWELL_S, log=print, weld=None, start=0, may=lambda: True):
    """The weld holds from number `start` on, and home, executed. Without `weld` the dwell is only counted. The line's
    station server gives weld(i, p, t): called with the arm standing at hold i (0..23; p = the weld point in world,
    m; t = s of motion so far), it makes the weld in real time and returns (seconds it took, done). may(): False once
    the robot has lost its permission to move. At an unfinished weld, a hold not reached, or a lost permission
    everything stops where it is. Returns (ok, motion s, dwell s, OMPL fallbacks, worst focus error mm, moves, holds done)."""
    total, dwell, ompl, worst_mm, ok, moves = 0.0, 0.0, 0, 0.0, True, 0
    for i, (k, s) in list(enumerate(HOLDS))[start:]:
        p = (x0 + (k - 5.5) * 0.028, s * 0.0575, top + WELD_Z)
        good, dur, err, bad = n.go(p, YAW, 'PTP')
        how = 'PTP'
        if not good and may():
            good, dur, err, bad = n.go(p, YAW, 'RRTConnectkConfigDefault', pipeline='ompl')
            how, ompl = 'OMPL', ompl + 1
        total += dur
        moves += 1
        if not good or how != 'PTP':
            log(f'  weld {k + 1:2d}{"+" if s > 0 else "-"}  {how}  {dur:.2f} s  {"ok" if good else "FAIL"}')
        if weld and not good:
            return False, total, dwell, ompl, worst_mm, moves, i
        worst_mm = max(worst_mm, err if np.isfinite(err) else np.inf)
        ok &= good
        spent, done = weld(i, p, total) if weld else (dwell_s, True)
        dwell += spent
        if not done:
            return False, total, dwell, ompl, worst_mm, moves, i
    good, dur, jerr = n.go_joints(HOME)
    total += dur
    moves += 1
    ok &= good
    return ok, total, dwell, ompl, worst_mm, moves, len(HOLDS)


def main():
    rclpy.init()
    n = P.Check(group='welder_arm', tip='s4b_focus', joints=JOINTS, touch=['s4b_scanner', 's4b_focus'],
                name='welder_check')
    with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
        xacro_in = Path(get_package_share_directory('motobat_description')) / 'urdf/welder_station.urdf.xacro'
        subprocess.run(['xacro', str(xacro_in), '-o', f.name], check=True)
        _, mounts = P.LC.urdf_fixtures_and_mounts(f.name)
    xyz, _ = mounts['s4b_']
    x0 = xyz[0]
    top = P.LC.PALLET_TOP
    scene = G4.module_scene(x0, top, 's5', pin_h=PIN_H)   # pre-weld: carrier and busbars, no CMC
    n.apply(world=scene)
    ok = n.state_valid(HOME)
    print(f'S4B: GP25 base at x {x0:.3f}, {-xyz[1]:.3f} m off the line, {xyz[2]:.3f} m up; home '
          f'{"valid" if ok else "IN COLLISION"}; module pre-weld: {len(scene)} boxes')

    mass, com, rows = wrist_load()
    print(f'wrist load: {mass:.1f} kg (S), centre of mass {(com * 1e3).round().astype(int).tolist()} mm from the flange (A)')
    for ax, m, mw, m_lim, i, i_lim in rows:
        print(f'   {ax}: moment {mw:5.1f} of {m_lim:.0f} N.m welding ({mw / m_lim:4.0%}), {m:5.1f} in the worst pose ({m / m_lim:4.0%}); inertia {i:4.2f} of {i_lim} kg.m^2 ({i / i_lim:4.0%})')

    ok_w, total, dwell, ompl, worst_mm, *_ = run_welds(n, x0, top)
    ok &= ok_w
    holds = HOLDS
    print(f'24 holds: every focus within {worst_mm:.3f} mm of its weld; {ompl} move(s) planned round an obstacle')
    print(f'cycle: {total:.2f} s of motion (home, 24 holds, home; accelerations A) + {dwell:.1f} s of scanning '
          f'({DWELL_S} s per hold, A) = {total + dwell:.1f} s  (at {DWELL_SENS_S} s per hold: '
          f'{total + len(holds) * DWELL_SENS_S:.1f} s)')
    n.apply(remove=[o.id for o in scene])
    print('PASS' if ok else 'FAIL')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
