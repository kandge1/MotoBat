#!/usr/bin/python3
"""The whole line in one ROS graph, checked. (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py           (all seven stations, mock hardware)
    ros2 run motobat_coordination line_check.py [--stations s1,s3a,...] [--no-move]

Per station, in its namespace:
  1. controllers: joint_state_broadcaster and the arm controller active (/<st>/controller_manager)
  2. state: the arm's current state is collision-free in its own planning scene
  3. one TF tree: world -> the station's tool frame, looked up on /tf, equals forward kinematics of
     the FULL line model (motobat_line.urdf.xacro) at the station's own /<st>/joint_states. This
     ties each station's model to the line's: same mount, same chain, same frame names, so a plan
     made in a station's scene is valid in the line.
  4. concurrent motion (unless --no-move): every station at once (one process each, as each arm has
     its own controller) plans and executes a joint move of +0.15 rad on joint 1 and back (Pilz PTP)
     through its own move_group. Reports each station's motion time and the wall time for all.
"""
import argparse
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from urdf_parser_py.urdf import URDF

HERE = Path(__file__).resolve().parent
J6 = ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')
STATIONS = {
    's1': dict(group='placer_arm', tip='s1_tcp', arm='placer_arm_controller'),
    's3a': dict(group='inspector_arm', tip='s3a_tool0', arm='inspector_arm_controller'),
    's3b': dict(group='inspector_arm', tip='s3b_tool0', arm='inspector_arm_controller'),
    's3c': dict(group='inspector_arm', tip='s3c_tool0', arm='inspector_arm_controller'),
    's4a': dict(group='gp4_arm', tip='s4a_tcp', arm='s4a_arm_controller'),
    's4b': dict(group='welder_arm', tip='s4b_focus', arm='welder_arm_controller'),
    's5': dict(group='gp4_arm', tip='s5_tcp', arm='s5_arm_controller'),
}


def joints(st):
    return [f'{st}_joint_{j}' for j in J6]


def rot(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def origin(o):
    T = np.eye(4)
    if o is None:
        return T
    xyz = o.xyz or [0, 0, 0]
    r, p, y = o.rpy or [0, 0, 0]
    T[:3, :3] = rot([0, 0, 1], y) @ rot([0, 1, 0], p) @ rot([1, 0, 0], r)
    T[:3, 3] = xyz
    return T


def fk(robot, tip, q):
    """world -> tip for joint values q (dict), walking the URDF's joints from the tip up."""
    parent = {j.child: j for j in robot.joints}
    T, link = np.eye(4), tip
    while link in parent:
        j = parent[link]
        M = origin(j.origin)
        if j.type in ('revolute', 'continuous'):
            R = np.eye(4)
            R[:3, :3] = rot(j.axis, q.get(j.name, 0.0))
            M = M @ R
        T = M @ T
        link = j.parent
    return T


def tf_matrix(t):
    T = np.eye(4)
    x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return T


def call(node, cli, req, timeout=10.0):
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result()


def static_checks(stations):
    with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
        xacro_in = Path(get_package_share_directory('motobat_description')) / 'urdf/motobat_line.urdf.xacro'
        subprocess.run(['xacro', str(xacro_in), '-o', f.name], check=True)
        line = URDF.from_xml_file(f.name)
    n = Node('line_check')
    buf = Buffer()
    TransformListener(buf, n)
    js = {}
    for st in stations:
        n.create_subscription(JointState, f'/{st}/joint_states', lambda m, st=st: js.__setitem__(st, m), 10)
    end = time.time() + 15
    while time.time() < end and len(js) < len(stations):
        rclpy.spin_once(n, timeout_sec=0.1)
    ok = True
    print('| station | controllers active | state valid | TF vs line FK, position | rotation |')
    print('|---|---|---|---|---|')
    for st in stations:
        cfg = STATIONS[st]
        res = call(n, n.create_client(ListControllers, f'/{st}/controller_manager/list_controllers'),
                   ListControllers.Request())
        active = sorted(c.name for c in (res.controller if res else []) if c.state == 'active')
        ctrl_ok = {'joint_state_broadcaster', cfg['arm']} <= set(active)
        m = js.get(st)
        valid = None
        if m is not None:
            req = GetStateValidity.Request(group_name=cfg['group'])
            req.robot_state = RobotState(joint_state=JointState(name=list(m.name), position=list(m.position)))
            r = call(n, n.create_client(GetStateValidity, f'/{st}/check_state_validity'), req)
            valid = bool(r and r.valid)
        dp = dr = float('nan')
        if m is not None:
            T_fk = fk(line, cfg['tip'], dict(zip(m.name, m.position)))
            end = time.time() + 5
            T_tf = None
            while time.time() < end and T_tf is None:
                rclpy.spin_once(n, timeout_sec=0.1)
                try:
                    T_tf = tf_matrix(buf.lookup_transform('world', cfg['tip'], Time()).transform)
                except Exception:  # noqa: BLE001 - not there yet
                    pass
            if T_tf is not None:
                dp = float(np.linalg.norm(T_tf[:3, 3] - T_fk[:3, 3]))
                dr = float(np.degrees(np.arccos(np.clip((np.trace(T_tf[:3, :3].T @ T_fk[:3, :3]) - 1) / 2, -1, 1))))
        good = ctrl_ok and valid and dp < 1e-6 and dr < 1e-4
        ok &= bool(good)
        print(f'| {st} | {"yes" if ctrl_ok else "NO: " + ",".join(active)} | {valid} | {dp * 1e3:.6f} mm | {dr:.6f} deg |'
              + ('' if good else ' FAIL'))
    n.destroy_node()
    return ok


def jog(st):
    """One station: joint 1 +0.15 rad and back through its own move_group (own process)."""
    sys.path.insert(0, str(HERE.parents[1] / 'motobat_gp7_moveit_config' / 'scripts'))
    import placer_check as P
    cfg = STATIONS[st]
    c = P.Check(group=cfg['group'], tip=cfg['tip'], joints=joints(st), touch=[], name=f'jog_{st}', ns=st)
    q0 = c.joints()
    q1 = list(q0)
    q1[0] += 0.15
    ok1, d1, _ = c.go_joints(q1)
    ok2, d2, _ = c.go_joints(q0)
    print(f'{st} {int(ok1 and ok2)} {d1 + d2:.3f}', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--stations', default=','.join(STATIONS))
    ap.add_argument('--no-move', action='store_true')
    ap.add_argument('--jog', help=argparse.SUPPRESS)
    a = ap.parse_args()
    rclpy.init()
    if a.jog:
        jog(a.jog)
        rclpy.shutdown()
        return
    stations = [s for s in a.stations.split(',') if s]
    ok = static_checks(stations)
    if not a.no_move:
        t = time.time()
        procs = {st: subprocess.Popen([sys.executable, __file__, '--jog', st], stdout=subprocess.PIPE, text=True)
                 for st in stations}
        rows = {st: p.communicate(timeout=180)[0].split() for st, p in procs.items()}
        wall = time.time() - t
        moved = [st for st, r in rows.items() if r[:2] == [st, '1']]
        ok &= len(moved) == len(stations)
        print(f'concurrent: {len(moved)} of {len(stations)} stations moved (joint 1 +0.15 rad and back), '
              + ', '.join(f'{st} {rows[st][2]} s' if len(rows[st]) == 3 else f'{st} FAIL' for st in stations)
              + f'; all done in {wall:.1f} s wall (process start included)')
    print('PASS' if ok else 'FAIL')
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
