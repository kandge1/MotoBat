#!/usr/bin/python3
"""One station of the line as a job server: /<st>/station_job (StationJob). (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py
    ros2 run motobat_coordination station_server.py s4a           (one process per station)

The line controller (line_cycle.py) sends a goal when a pallet has stopped at the station; the
result comes back with the arm home, clear of the pallet's path. Each job is the station's own
acceptance-check code, so a cycle time here is the same motion the checks measured:

  s1        GP7: end plate A, 12 cells, end plate B, each place straight to the next pick, home at the
            end (placer_check.run_parts, layout 'gp7', home_each=False, as 3.2's cycle; nominal
            places: the 3.4 vision loop is not in the line run, its measurement takes ~70 ms a cell)
  s3a/b/c   HC10DT: the stage's inspection plan (task 2.9, variant s1 'arm filling the fixed pass's
            gaps', re-planned inside +-0.9 m range limits: data/reach/p29_s1_fixed_band) flown as one trajectory through the cell's own
            controller (motobat_bringup line_demo.build: transit legs as planned, sweeps at their
            capture speed, snapshots held). The trajectory is checked point by point against the
            cell's model (its overhead frame and the conveyor, new in inspector_config) on start.
            S3a: pre_busbar, S3b: pre_weld, S3c: post_weld.
  s4a       GP4: busbar carrier (gp4_check's parts, layout 'gp4a')
  s4b       GP25: 24 weld holds with 0.25 s of scanning each (welder_check.run_welds, hold=True). For
            RViz (/line/process, 3 Dec) each hold draws the beam from the scanner window to the focus,
            a 'LASER ON' sign over the enclosure, and leaves a weld dot; the beam is a picture only
            (the 1070 nm fibre laser is invisible, and its galvo pattern is defectgen's).
  s5        GP4: CMC, then cover (layout 'gp4b')

The module as it reaches each floor station is in that station's planning scene for the job (the
same boxes the checks use) and leaves with the pallet. Times: motion_s from the executed
trajectories (machine time, accelerations A); process_s for capture or scanning; wall_s includes
planning. Not modelled: gripper close/open and vacuum times (A: 0), as in 3.1-3.3b.
"""
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from motobat_interfaces.action import StationJob

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
for p in ('motobat_gp7_moveit_config', 'motobat_gp4_moveit_config', 'motobat_gp25_moveit_config', 'motobat_bringup'):
    sys.path.insert(0, str(SRC / p / 'scripts'))
import placer_check as P  # noqa: E402
import gp4_check as G4  # noqa: E402
import welder_check as W  # noqa: E402
import line_demo as LD  # noqa: E402

ROOT = Path(os.environ.get('MOTOBAT_ROOT', HERE.parents[2]))
REACH = ROOT / 'data/reach/p29_s1_fixed_band/reach.json'   # the 2.9 plan re-planned with --band 0.9 (refine group 4)
J6 = ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')
S3_STAGE = {'s3a': 'pre_busbar', 's3b': 'pre_weld', 's3c': 'post_weld'}


def joints(st):
    return [f'{st}_joint_{j}' for j in J6]


def mount(st):
    """World position of the station's base mount, from its station xacro."""
    desc = Path(get_package_share_directory('motobat_description')) / 'urdf'
    files = {'s1': ('placer_station.urdf.xacro', []), 's4a': ('gp4_station.urdf.xacro', ['station:=s4a']),
             's5': ('gp4_station.urdf.xacro', ['station:=s5']), 's4b': ('welder_station.urdf.xacro', [])}
    name, args = files[st]
    with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
        subprocess.run(['xacro', str(desc / name), *args, '-o', f.name], check=True)
        _, mounts = P.LC.urdf_fixtures_and_mounts(f.name)
    return mounts[f'{st}_'][0]


class Station(Node):
    def __init__(self, st):
        super().__init__(f'{st}_station_server', namespace=st)
        self.st = st
        self.lock = threading.Lock()
        self.top = P.LC.PALLET_TOP
        if st in S3_STAGE:
            self.mv = P.Check(group='inspector_arm', tip=f'{st}_tool0', joints=joints(st), touch=[],
                              name=f'{st}_job_moveit', ns=st)
            self.arm = ActionClient(self.mv, FollowJointTrajectory, f'/{st}/inspector_arm_controller/follow_joint_trajectory')
            res = json.loads(REACH.read_text())['results'][0]
            self.home = res['home']
            self.plan = res['sequences'][S3_STAGE[st]]
            self.views = {v['id']: v for v in res['views']}
            self.preflight()
        else:
            cfg = dict(s1=('placer_arm', 's1_tcp', ['s1_gripper', 's1_tcp'], P.HOME),
                       s4a=('gp4_arm', 's4a_tcp', ['s4a_gripper', 's4a_tcp'], G4.STATIONS['s4a']['home']),
                       s5=('gp4_arm', 's5_tcp', ['s5_gripper', 's5_tcp'], G4.STATIONS['s5']['home']),
                       s4b=('welder_arm', 's4b_focus', ['s4b_scanner', 's4b_focus'], W.HOME))[st]
            group, tip, touch, self.home = cfg
            self.mv = P.Check(group=group, tip=tip, joints=joints(st), touch=touch, name=f'{st}_job_moveit', ns=st)
            xyz = mount(st)
            self.x0, self.d = xyz[0], -xyz[1]
            if st == 's4b':
                self.proc = self.create_publisher(MarkerArray, '/line/process', 50)
        self.server = ActionServer(self, StationJob, 'station_job', self.execute, callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'{st} station server ready')

    # -- inspection cells ------------------------------------------------------------------
    def trajectory(self, start):
        pts, wins, _ = LD.build(self.plan, self.views, self.home, start, snap_dwell=None)   # the plan's capture times
        if max(abs(a - b) for a, b in zip(start, self.home)) < 1e-3:
            # already home: build()'s first leg is a >= 2 s move to home (Gazebo's unplanned start); drop it
            t_home = pts[1][1]
            pts = [(q, t - t_home) for q, t in pts[1:]]
            wins = [(a - t_home, b - t_home, k) for a, b, k in wins]
        return pts, wins

    def preflight(self):
        """Every point of the stage's flight, collision-checked in this cell's own model."""
        pts, _ = self.trajectory(self.home)
        req = GetStateValidity.Request(group_name='inspector_arm')
        bad = 0
        for q, _t in pts:
            req.robot_state = RobotState(joint_state=JointState(name=joints(self.st), position=[float(v) for v in q]))
            bad += not self.mv.call(self.mv.valid, req).valid
        self.preflight_result = (len(pts), bad)
        self.get_logger().info(f'{self.st} {S3_STAGE[self.st]} flight: {len(pts)} points, {bad} in collision with the cell model')

    def fly(self):
        start = self.mv.joints()
        pts, wins = self.trajectory(start)
        goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=joints(self.st)))
        for q, t in pts:
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))))
        self.arm.wait_for_server()
        fut = self.arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.mv, fut)
        h = fut.result()
        if not h.accepted:
            return False, 0.0, 0.0, 'trajectory rejected'
        rf = h.get_result_async()
        rclpy.spin_until_future_complete(self.mv, rf)
        code = rf.result().result.error_code
        capture = sum(b - a for a, b, _ in wins)
        total = pts[-1][1]
        return code == 0, total - capture, capture, f'{len(self.plan["order"])} views, {len(pts)} points, error code {code}'

    # -- the job -----------------------------------------------------------------------------
    def execute(self, gh):
        with self.lock:
            t0 = time.time()
            res = StationJob.Result()
            fb = StationJob.Feedback(phase='working')
            gh.publish_feedback(fb)
            st = self.st
            if st in S3_STAGE:
                ok, motion, process, msg = self.fly()
                res.moves, res.fallbacks = len(self.plan['order']) + 1, 0
                n_pts, bad = self.preflight_result
                ok &= bad == 0
                msg += f'; preflight {bad} of {n_pts} points in collision'
            else:
                scene = self.scene()
                self.mv.apply(world=scene)
                process = 0.0
                if st == 's4b':
                    ok, motion, process, fallbacks, worst, moves = W.run_welds(self.mv, self.x0, self.top, hold=True,
                                                                               log=self.get_logger().info,
                                                                               on_hold=self.laser)
                    self.laser(None, None, False)                          # the pallet leaves: clear the dots
                    placed, msg = [], f'24 holds, worst focus error {worst:.3f} mm'
                else:
                    layout = {'s1': 'gp7', 's4a': 'gp4a', 's5': 'gp4b'}[st]
                    sizes = G4.COLLISION_SIZE if st != 's1' else None
                    ok, motion, fallbacks, placed, moves = P.run_parts(self.mv, layout, self.x0, self.d, self.top, self.home,
                                                                      sizes, log=lambda *_: None, home_each=(st != 's1'))
                    msg = f'{len(placed)} parts placed'
                self.mv.apply(remove=[o.id for o in scene] + placed)      # the pallet leaves with them
                res.moves, res.fallbacks = moves, fallbacks
            res.ok, res.motion_s, res.process_s = bool(ok), float(motion), float(process)
            res.wall_s, res.message = time.time() - t0, msg
            self.get_logger().info(f'{gh.request.module_id}: {"ok" if ok else "FAIL"} motion {motion:.2f} s + process '
                                   f'{process:.2f} s ({res.wall_s:.1f} s wall; {res.fallbacks} OMPL); {msg}')
            (gh.succeed if ok else gh.abort)()
            return res

    # -- S4b laser, drawn ------------------------------------------------------------------------
    WINDOW = 0.3295             # m, the scanner's work distance: exit window to focus (line_tools.xacro, S)

    def laser(self, i, p, on):
        """run_welds' on_hold: beam and sign while the laser is on; a weld dot once hold i is done.
        i None = clear every dot (end of the job)."""
        arr = MarkerArray()
        if on:
            cone = Marker(ns='s4b_beam', id=0, type=Marker.TRIANGLE_LIST, action=Marker.ADD, frame_locked=True)
            cone.header.frame_id = 's4b_focus'           # z out of the tool: the window is at -WINDOW
            cone.pose.orientation.w = 1.0
            cone.scale.x = cone.scale.y = cone.scale.z = 1.0
            cone.color.r, cone.color.g, cone.color.b, cone.color.a = 1.0, 0.1, 0.05, 0.8
            r, n = 0.018, 24                             # converging from the window, drawn 36 mm wide (the head's aperture is not published)
            for k in range(n):
                a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
                cone.points += [Point(), Point(x=r * math.cos(a0), y=r * math.sin(a0), z=-self.WINDOW),
                                Point(x=r * math.cos(a1), y=r * math.sin(a1), z=-self.WINDOW)]
            spot = Marker(ns='s4b_beam', id=1, type=Marker.SPHERE, action=Marker.ADD, frame_locked=True)
            spot.header.frame_id = 's4b_focus'
            spot.pose.orientation.w = 1.0
            spot.scale.x = spot.scale.y = spot.scale.z = 0.016
            spot.color.r, spot.color.g, spot.color.b, spot.color.a = 1.0, 0.95, 0.6, 0.95
            sign = Marker(ns='s4b_beam', id=2, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text='LASER\nON')
            sign.header.frame_id = 'world'
            sign.pose.position.x, sign.pose.position.y, sign.pose.position.z = float(self.x0) + 0.25, 0.45, 1.55
            sign.pose.orientation.w = 1.0
            sign.scale.z = 0.08
            sign.color.r, sign.color.g, sign.color.b, sign.color.a = 1.0, 0.15, 0.1, 1.0
            arr.markers = [cone, spot, sign]
        else:
            arr.markers = [Marker(ns='s4b_beam', id=k, action=Marker.DELETE) for k in range(3)]
            if i is None:
                arr.markers += [Marker(ns='s4b_welds', id=k, action=Marker.DELETE) for k in range(len(W.HOLDS))]
            else:
                dot = Marker(ns='s4b_welds', id=i, type=Marker.CYLINDER, action=Marker.ADD)
                dot.header.frame_id = 'world'
                dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = (float(v) for v in p)
                dot.pose.orientation.w = 1.0
                dot.scale.x, dot.scale.y, dot.scale.z = 0.006, 0.006, 0.001
                dot.color.r, dot.color.g, dot.color.b, dot.color.a = 1.0, 0.6, 0.15, 1.0
                arr.markers = arr.markers + [dot]
        self.proc.publish(arr)

    def scene(self):
        b, x0, top = P.box, self.x0, self.top
        if self.st == 's1':
            return [b('pallet', (0.405, 0.201, 0.020), (x0, 0.0, top - 0.010)),
                    b('cooling_plate', (0.355, 0.151, 0.004), (x0, 0.0, top + 0.002))]
        return G4.module_scene(x0, top, 's4a' if self.st == 's4a' else 's5')   # s4b: pre-weld = s5's boxes


def main():
    st = sys.argv[1]
    rclpy.init(args=sys.argv[2:])
    n = Station(st)
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    try:
        ex.spin()
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
