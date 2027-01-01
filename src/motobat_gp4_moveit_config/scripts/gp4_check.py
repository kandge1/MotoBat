#!/usr/bin/python3
"""Acceptance check for a GP4 station through move_group. (task 3.3)

    ros2 launch motobat_gp4_moveit_config demo.launch.py station:=s4a use_rviz:=false
    ros2 run motobat_gp4_moveit_config gp4_check.py --station s4a          (then the same for s5)

The module arrives as it would at that station (boxes from the CAD bounds, module_spec.md §7):
    S4a (pre-carrier):  pallet, cooling plate, the cell block (cells + pads, tops at 95 mm), end
                        plates and side plates (tops at 105 mm), 24 terminals (95 - 101 mm).
    S5 (post-weld):     the same, plus the busbar carrier (95 - 98 mm under the CMC's recess) and
                        the busbars (101 - 103.6 mm).
Then every part this station handles is executed from home and back, in order:
    S4a  carrier                        S5  CMC, then cover
as home -> PTP above the magazine -> LIN pick -> attach -> LIN up -> PTP above its place ->
LIN place -> detach -> LIN up -> PTP home (Pilz = Yaskawa MOVJ / MOVL), on the gripper yaw (0 or
180 deg: the vacuum gripper is symmetric) that has a collision-free solution, preferring no wrist
turn; a PTP whose straight joint path is blocked falls back to OMPL, and is counted. Every planned
point is re-checked with /check_state_validity; every move must end within 1 mm / 0.1 deg.

Stated simplifications: the carrier rests on the cell tops with the terminals through its
openings; for collision it is its top layer only (101.5 - 102 mm, above the terminals). Parts are
0.5 mm undersize per side and 1 mm short, as at S1 (placer_check.py), so resting contact is not a
collision. Cycle times use the assumed accelerations (joint_limits, A) and leave out vacuum time.
"""
import argparse
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'motobat_gp7_moveit_config' / 'scripts'))
import placer_check as P  # noqa: E402

STATIONS = {
    's4a': dict(layout='gp4a', home=[1.7088, 0.2875, 0.3037, 0.0, -1.5869, -0.138]),
    's5': dict(layout='gp4b', home=[1.7088, 0.2873, 0.2999, 0.0, -1.5834, -0.138]),
}
PLACE_YAWS = (math.pi,)                 # the gripper's bushes are on one side: over the pallet pins only at 180 deg
COLLISION_SIZE = {'carrier': (0.333, 0.146, 0.0015)}  # its top layer, 101.5 - 102 mm (0.5 mm over the terminals)


def module_scene(x0, top, station, pin_h=P.PIN_TIP):
    """The module as it reaches the station, as world boxes (m). pin_h: the pallet pins' height."""
    b = P.box
    objs = [b('pallet', (0.405, 0.201, 0.020), (x0, 0.0, top - 0.010)),
            b('cooling_plate', (0.355, 0.151, 0.004), (x0, 0.0, top + 0.002)),
            b('cell_block', (0.3345, 0.148, 0.091), (x0, 0.0, top + 0.004 + 0.0455))]
    objs += P.pallet_pins(x0, top, pin_h)
    for s in (-1, 1):
        objs.append(b(f'end_plate_{s:+d}', (0.01025, 0.148, 0.101), (x0 + s * 0.172375, 0.0, top + 0.004 + 0.0505)))
        objs.append(b(f'side_plate_{s:+d}', (0.355, 0.0015, 0.101), (x0, s * 0.07475, top + 0.004 + 0.0505)))
    for k in range(12):
        x = x0 + (k - 5.5) * 0.028
        flip = (k // 3) % 2 == 1
        for ly, ty in ((0.0575, 0.022), (-0.0492, 0.0385)):
            y = -ly if flip else ly
            objs.append(b(f'terminal_{k}_{ty:.3f}', (0.0185, ty, 0.006), (x, y, top + 0.098)))
    if station == 's5':
        objs.append(b('carrier', (0.333, 0.146, 0.003), (x0, 0.0, top + 0.0965)))
        for s in (-1, 1):
            objs.append(b(f'busbars_{s:+d}', (0.3165, 0.0175, 0.0026), (x0, s * 0.05475, top + 0.1023)))
    return objs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--station', choices=list(STATIONS), required=True)
    a = ap.parse_args()
    cfg = STATIONS[a.station]
    st = a.station
    joints = [f'{st}_joint_{j}' for j in ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')]
    rclpy.init()
    n = P.Check(group='gp4_arm', tip=f'{st}_tcp', joints=joints, touch=[f'{st}_gripper', f'{st}_tcp'],
                name='gp4_check')
    with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
        xacro_in = Path(get_package_share_directory('motobat_description')) / 'urdf/gp4_station.urdf.xacro'
        subprocess.run(['xacro', str(xacro_in), f'station:={st}', '-o', f.name], check=True)
        _, mounts = P.LC.urdf_fixtures_and_mounts(f.name)
    xyz, _ = mounts[f'{st}_']
    x0, d = xyz[0], -xyz[1]
    top = P.LC.PALLET_TOP
    scene = module_scene(x0, top, st)
    n.apply(world=scene)
    home = cfg['home']
    ok = n.state_valid(home)
    print(f'{st.upper()}: GP4 base at x {x0:.3f}, {d:.3f} m off the line; home {"valid" if ok else "IN COLLISION"}; '
          f'module as it arrives: {len(scene)} boxes')
    ok_parts, total, ompl, placed, _ = P.run_parts(n, cfg['layout'], x0, d, top, home, COLLISION_SIZE, place_yaws=PLACE_YAWS)
    ok &= ok_parts
    print(f'{st.upper()}: {total:.2f} s of motion for the station\'s parts (accelerations A, no vacuum time); '
          f'{ompl} move(s) planned round an obstacle')
    n.apply(remove=[o.id for o in scene] + placed)
    print('PASS' if ok else 'FAIL')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
