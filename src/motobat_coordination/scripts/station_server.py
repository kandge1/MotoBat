#!/usr/bin/python3
"""One station of the line as a job server: /<st>/station_job (StationJob). (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py
    ros2 run motobat_coordination station_server.py s4a           (one process per station; s4b also takes --no-aim)

The line controller (line_cycle.py) sends a goal when a pallet has stopped at the station; the
result comes back with the arm home, clear of the pallet's path. Each job is the station's own
acceptance-check code, so a cycle time here is the same motion the checks measured:

  s1        GP7: end plate A, 12 cells, end plate B, each place straight to the next pick, home at the
            end (placer_check.run_parts, layout 'gp7', home_each=False, as 3.2's cycle; nominal
            places: the 3.4 vision loop is not in the line run, its measurement takes ~70 ms a cell).
            The cell buffer (cell_buffer.py) turns the next cell in order to the pick point while the arm is
            away; if it is not there in time, the wait is added to the process time
  s1b       no arm (1 Jan 2027): the press squeezes the stack to length, two heads bring the side plates,
            four fixed lasers weld them to the end plates, and only then the press opens (S1B_S). The job
            runs its lasers through the checked interlock (motobat_safety laser_interlock.py): no beam is on
            unless the logic allows it. The shutters close and open while the press does, and add no time.
            If the laser trips in a seam, the job fails and the press keeps holding the stack; the next job for
            the same module goes on from there. To trip it by hand, in another terminal (any event of
            laser_interlock.events):
              ros2 topic pub --once -w 1 /s1b/safety_event std_msgs/msg/String "{data: estop_press}"
            then estop_release, and reset.
            The side plates stand in a channel on each side of the cell, loaded from a shelf outside it. After a job
            one plate a side slides to its head (FEED_S, while the pallets change). Without plates a job does not
            start. To load some by hand (plates a side; a negative number takes plates out):
              ros2 topic pub --once -w 1 /s1b/load_plates std_msgs/msg/Int32 "{data: 100}"
  s3a/b/c   HC10DT: the stage's inspection plan (task 2.9, variant s1 'arm filling the fixed pass's
            gaps', re-planned inside +-0.9 m range limits: data/reach/p29_s1_fixed_band) flown as one trajectory through the cell's own
            controller (motobat_bringup line_demo.build: transit legs as planned, sweeps at their
            capture speed, snapshots held). The trajectory is checked point by point against the
            cell's model (its overhead frame and the conveyor, new in inspector_config) on start.
            S3a: pre_busbar, S3b: pre_weld, S3c: post_weld. S3b then sends what it measured of the
            busbars to S4b (/line/defect_report, 1 Jan 2027). No scan runs in the line, so the numbers are
            a simulated module's plus S3b's real measured accuracy (weld_aim.simulated).
            For RViz (/line/process, 1 Jan 2027; only while somebody watches) the laser's sheet of light, its line on the
            module and the surface it has passed over are drawn (scan_light.py), and at S3a the camera's light. The
            controller's feedback says where in the flight the arm is, so the light also follows a slowed arm. On the line
            the scanned surface rides on with the pallet for RIDE_S. A picture of a clean module, not a scan
  s4a       GP4: busbar carrier (gp4_check's parts, layout 'gp4a')
  s4b       GP25: 24 weld holds with 0.25 s of scanning each (welder_check.run_welds). For
            RViz (/line/process, 3 Dec) each hold draws the beam from the scanner window to the focus,
            a 'LASER ON' sign over the enclosure, and leaves a weld dot; the beam is a picture only
            (the 1070 nm fibre laser is invisible, and its galvo pattern is defectgen's). The press plate
            comes down on the busbars first and lifts after the last weld (PLATE_S each way).
            The scanner aims each weld where S3b saw the copper (weld_aim.py); without a report for the
            module it refuses to weld. --no-aim: taught points (S4b started on its own, without S3b).
            Laser and arm go through the checked interlock (1 Jan 2027), as S1b's laser does. The laser comes on only
            with the shutters down and the arm seen standing at a weld pose in its own joint states for STILL_S (the
            stand-in for the GP25's safety unit; not the job's word for it). The arm gets each move only with the
            interlock's permission; a trip (/s4b/safety_event, as at S1b) stops it where it is. The job then fails,
            the press plate stays down, and the next job for the same module goes on with the weld that was cut off.
            Somebody who asks for the door in mid-job gets it once the module is done
  s5        GP4: CMC, then cover (layout 'gp4b')

The module as it reaches each floor station is in that station's planning scene for the job (the
same boxes the checks use) and leaves with the pallet. Times: motion_s from the executed
trajectories (machine time, accelerations A); process_s for capture or scanning; wall_s includes
planning. The moving parts of the presses and the cell buffer are markers on /line/tools (latched). Not modelled: gripper close/open and vacuum times (A: 0), as in 3.1-3.3b.
"""
import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from urdf_parser_py.urdf import URDF
from visualization_msgs.msg import Marker, MarkerArray

from motobat_interfaces.action import StationJob
from motobat_interfaces.msg import DefectReport, KeyValue, Measurement

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
for p in ('motobat_gp7_moveit_config', 'motobat_gp4_moveit_config', 'motobat_gp25_moveit_config', 'motobat_bringup',
          'motobat_safety'):         # not in package.xml: motobat_safety already depends on this package
    sys.path.insert(0, str(SRC / p / 'scripts'))
import placer_check as P  # noqa: E402
import gp4_check as G4  # noqa: E402
import welder_check as W  # noqa: E402
import line_demo as LD  # noqa: E402
import laser_interlock as LI  # noqa: E402
import stack_press as SP  # noqa: E402
import weld_aim as A  # noqa: E402
import scan_light as SL  # noqa: E402
import line_scene as LS  # noqa: E402
from line_check import fk  # noqa: E402
from cell_buffer import STEP, CellBuffer  # noqa: E402

ROOT = Path(os.environ.get('MOTOBAT_ROOT', HERE.parents[2]))
REACH = ROOT / 'data/reach/p29_s1_fixed_band/reach.json'   # the 2.9 plan re-planned with --band 0.9 (refine group 4)
J6 = ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')
# S1b, s (A): press arms in, shoes closed at 3 kN, side plates on, 80 mm seams at 100 mm/s (defectgen's assumed weld
# speed) on all four corners at once, a moment to set, everything opens, arms out: 4.5 s in all
S1B_S = dict(swing=0.8, close=0.7, heads=0.5, weld=0.8, set=0.2, open=0.7, out=0.8)
STOCK, FEED_S = 200, 1.0                          # side plates a channel holds (0.30 m of it, 29 kg); s for one to slide to its head (A)
CH_X, PLATE_T, QUEUE_Y = -0.460, 0.0015, 0.154    # m: the channels' middle, a plate's thickness, the inner face of the next one (tools/line_cad.py)
SHUTTER = (0.02, 0.34, 0.27)                      # m: the roller shutters of S1b and S4b, in the pallet openings above the belt (z 0.83-1.10)
PLATE_S = 0.5                                     # s: the S4b press plate down, and up again (A)
PRESS_BACK, PRESS_OPEN, PLATE_LIFT, HEAD_BACK = 0.245, 0.005, 0.040, 0.080     # m (tools/line_cad.py)
SEAM_X, SEAM_Y, SEAM_Z, TILT, WINDOW_S1B = 0.1724, 0.0755, (0.014, 0.094), math.radians(20), 0.200    # m (same file)
STILL_RAD = 2e-5                                  # rad: joints that move less than this for LI.STILL_S stand still
WELD_ZONE = (0.160, 0.064, 0.005, math.radians(1.0))    # m, m, m, rad: focus within this of the welds' middle, tool pointing down (A)
RING_R = 0.174                                    # m, line_layout.xacro ring_r
S3_STAGE = {'s3a': 'pre_busbar', 's3b': 'pre_weld', 's3c': 'post_weld'}
LIGHT_S, RIDE_S = 0.010, 6.0                      # s: a laser line is drawn every 10 ms of a sweep (2 mm at 200 mm/s); the scanned surface rides on with the pallet
FLASH_S = 0.5                                     # s the camera's light is shown; the real exposure is 0.1 s, too short to see
ZIVID_TAN = math.tan(math.radians(52.84 / 2)), math.tan(math.radians(45.14 / 2))      # Zivid 2+ M60 field of view (S)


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


class Permitted:
    """S4b's arm behind its safety unit: every move needs the interlock's permission. Everything else is the arm's."""

    def __init__(self, arm, station):
        self.arm, self.station = arm, station

    def __getattr__(self, name):
        return getattr(self.arm, name)

    def move(self, f, refused, *a, **k):
        s = self.station
        with s.il_lock:
            if not s.il.do('robot_moves'):
                return refused
            s.started = False                                 # it stands still again once it has moved, and stopped
        r = f(*a, **k)
        s.started = True                                      # or had nowhere to go
        return r

    def go(self, *a, **k):
        return self.move(self.arm.go, (False, 0.0, math.nan, 0), *a, **k)

    def go_joints(self, *a, **k):
        return self.move(self.arm.go_joints, (False, 0.0, math.inf), *a, **k)


class Station(Node):
    def __init__(self, st, aimed=True, module=None):
        super().__init__(f'{st}_station_server', namespace=st)
        self.st, self.aimed = st, aimed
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
            self.mv.apply(world=P.pallet_pins(self.stop_x(), self.top))      # the pallet's pins, for the preflight check
            self.preflight()
            self.light_setup(module or ROOT / 'data/stations/module_clean')
            if st == 's3b':
                self.report_pub = self.create_publisher(DefectReport, '/line/defect_report', 10)
        elif st == 's1b':
            self.x0 = self.stop_x()
            self.open_publishers()
            self.s1b = dict(back=1.0, open=1.0, heads=1.0, z=0.5, plates=True, feed=1.0, shut=0.0)
            self.stock, self.feeder = STOCK, None                    # side plates in each channel; the thread that feeds one
            self.walls = [self.layout(f's1b_wall_{w}_x') for w in ('up', 'down')]
            self.draw_s1b()
            self.il, self.il_lock = LI.Interlock(LI.S1B), threading.RLock()
            self.il.do('reset', 'shutter_in_open_req', 'shutter_out_open_req')       # switched on, and reset by the operator
            self.held = None                                         # (module, share of the seams done) after a trip
            self.create_subscription(String, 'safety_event', self.on_safety_event, 10, callback_group=ReentrantCallbackGroup())
            self.create_subscription(Int32, 'load_plates', self.on_load, 10, callback_group=ReentrantCallbackGroup())
        else:
            cfg = dict(s1=('placer_arm', 's1_tcp', ['s1_gripper', 's1_tcp'], P.HOME),
                       s4a=('gp4_arm', 's4a_tcp', ['s4a_gripper', 's4a_tcp'], G4.STATIONS['s4a']['home']),
                       s5=('gp4_arm', 's5_tcp', ['s5_gripper', 's5_tcp'], G4.STATIONS['s5']['home']),
                       s4b=('welder_arm', 's4b_focus', ['s4b_scanner', 's4b_focus'], W.HOME))[st]
            group, tip, touch, self.home = cfg
            self.mv = P.Check(group=group, tip=tip, joints=joints(st), touch=touch, name=f'{st}_job_moveit', ns=st)
            xyz = mount(st)
            self.x0, self.d = xyz[0], -xyz[1]
            if st in ('s1', 's4b'):
                self.open_publishers()
            if st == 's1':
                self.buffer = CellBuffer(np.random.default_rng(0), 0.5 / 3)      # +-0.5 mm is 3 sigma (A)
                self.on_ring = set(range(12))
                self.draw_ring(self.buffer.angle)
            if st == 's4b':
                self.reports = {}                                    # module -> what S3b measured
                self.create_subscription(DefectReport, '/line/defect_report', self.on_report, 10,
                                         callback_group=ReentrantCallbackGroup())
                self.s4b = dict(up=1.0, shut=0.0)
                self.walls = [self.layout(f's4b_wall_{w}_x') for w in ('up', 'down')]
                self.il, self.il_lock = LI.Interlock(LI.S4B), threading.RLock()
                self.il.do('reset', 'shutter_in_open_req', 'shutter_out_open_req')       # switched on, and reset by the operator
                self.draw_s4b()
                self.held, self.want_in = None, False                # a module that a trip stopped; somebody waits at the door
                self.gp25, self.base, self.jnames = P.LC.Station('gp25'), np.array(xyz), joints(st)
                self.q_ref, self.t_moved, self.started = None, 0.0, True
                self.mv = Permitted(self.mv, self)
                self.stop_pub = self.create_publisher(String, 'trajectory_execution_event', 1)
                self.create_subscription(JointState, 'joint_states', self.watch_arm, 50, callback_group=MutuallyExclusiveCallbackGroup())
                self.create_subscription(String, 'safety_event', self.on_safety_event, 10, callback_group=ReentrantCallbackGroup())
        self.server = ActionServer(self, StationJob, 'station_job', self.execute, callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'{st} station server ready')

    def stop_x(self):
        return self.layout(f'{self.st}_datum_x')

    @staticmethod
    def layout(name):
        text = (Path(get_package_share_directory('motobat_description')) / 'urdf/line_layout.xacro').read_text()
        return float(re.search(rf'name="{name}"\s+value="([-\d.]+)"', text).group(1))

    def open_publishers(self):
        self.tools = self.create_publisher(MarkerArray, '/line/tools', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.proc = self.create_publisher(MarkerArray, '/line/process', 50)

    # -- moving equipment, drawn. /line/tools is latched with depth 1: every message holds all of a station's parts ---
    def tool(self, i, mesh, xyz, flip=False, yaw=0.0, rgba=(0.95, 0.65, 0.1, 1.0)):
        """A mesh from meshes/line, or a box if `mesh` is its size (m). flip: turned 180 deg about y."""
        m = Marker(ns=f'{self.st}_tools', id=i, action=Marker.ADD)
        m.header.frame_id = 'world'
        if isinstance(mesh, str):
            m.type, m.mesh_resource = Marker.MESH_RESOURCE, f'package://motobat_description/meshes/line/{mesh}.stl'
            m.scale.x = m.scale.y = m.scale.z = 0.001
        else:
            m.type = Marker.CUBE
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in mesh)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in xyz)
        if flip:
            m.pose.orientation.y, m.pose.orientation.w = 1.0, 0.0
        else:
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def draw_s4b(self, **change):
        """S4b from its state: up 1 = press plate lifted, 0 = on the busbars; shut 1 = both pallet shutters down. The
        lamp over the operator's door: green = locked, red = unlocked."""
        with self.il_lock:
            self.s4b.update(change)
            v, locked = self.s4b, self.il.s.lock
            self.lamp = locked
            self.tools.publish(MarkerArray(markers=[
                self.tool(0, 's4b_press_plate', (self.x0, 0.0, self.top + PLATE_LIFT * v['up'])),
                *(self.tool(1 + i, SHUTTER, (x, 0.0, 0.965 + SHUTTER[2] * (1.0 - v['shut'])), rgba=(0.85, 0.35, 0.1, 1.0)) for i, x in enumerate(self.walls)),
                self.tool(3, (0.20, 0.03, 0.06), (self.x0, self.layout('s4b_wall_y_lo') - 0.04, 1.70), rgba=(0.1, 0.8, 0.2, 1.0) if locked else (0.95, 0.1, 0.1, 1.0))]))

    def draw_ring(self, deg):
        """S1's cell buffer turned by deg, with the cells that are on it."""
        mx, my, _ = P.LC.ASSUMED['magazine']['cell']
        cx, cy = self.x0 + mx, -self.d + my - RING_R
        ms = [self.tool(0, 'cell_ring', (cx, cy, self.top), yaw=math.radians(deg), rgba=(0.6, 0.62, 0.66, 1.0))]
        for p in range(12):
            a = math.radians(p * STEP + deg)
            m = self.tool(1 + p, (0.0265, 0.148, 0.091), (cx - RING_R * math.sin(a), cy + RING_R * math.cos(a), self.top + 0.0495),
                          yaw=a, rgba=(0.13, 0.33, 0.72, 1.0))
            if p not in self.on_ring:
                m.action = Marker.DELETE
            ms.append(m)
        self.tools.publish(MarkerArray(markers=ms))

    def draw_s1b(self, **change):
        """S1b from its state: back 1 = press arms parked, 0 = over the pallet; open 1 = shoes 5 mm off the end
        plates, 0 = on them; heads 1 = drawn back, 0 = side plates on the module; z 0..1 = laser heads at the
        bottom .. top of the seams; plates: side plates held by the heads ('on': standing on the module); feed 0..1 =
        the next plates on their way from the channels to the heads; shut 1 = the two pallet shutters down."""
        self.s1b.update(change)
        v, x0, top = self.s1b, self.x0, self.top
        x, y, h = 0.1775 + PRESS_OPEN * v['open'], PRESS_BACK * v['back'], HEAD_BACK * v['heads']
        z = SEAM_Z[0] + (SEAM_Z[1] - SEAM_Z[0]) * v['z']
        ms = [self.tool(0, 's1b_press_arm', (x0 - x, y, top + 0.055)), self.tool(1, 's1b_press_arm', (x0 + x, y, top + 0.055), flip=True)]
        for i, (s, yaw) in enumerate(((1, 0.0), (-1, math.pi))):
            at = 0.0 if v['plates'] == 'on' else h
            plate = self.tool(6 + i, (0.355, 0.0014, 0.101), (x0 + CH_X * (1.0 - v['feed']), s * (0.07475 + at), top + 0.0545), rgba=(0.68, 0.70, 0.74, 1.0))
            n = self.stock * PLATE_T                                          # the plates in the channel, and the follower that pushes them on
            queue = self.tool(10 + i, (0.355, max(n, 1e-4), 0.101), (x0 + CH_X, s * (QUEUE_Y + n / 2), top + 0.0545), rgba=(0.68, 0.70, 0.74, 1.0))
            if not v['plates']:
                plate.action = Marker.DELETE
            if not self.stock:
                queue.action = Marker.DELETE
            ms += [self.tool(2 + i, 's1b_side_head', (x0, s * (SEAM_Y + h), top + 0.0545), yaw=yaw),
                   self.tool(4 + i, 's1b_weld_pair', (x0, s * SEAM_Y, top + z), yaw=yaw, rgba=(0.25, 0.27, 0.32, 1.0)), plate, queue,
                   self.tool(12 + i, (0.360, 0.005, 0.110), (x0 + CH_X, s * (QUEUE_Y + n + 0.0025), top + 0.061)),
                   self.tool(8 + i, SHUTTER, (self.walls[i], 0.0, 0.965 + SHUTTER[2] * (1.0 - v['shut'])), rgba=(0.85, 0.35, 0.1, 1.0))]
        self.tools.publish(MarkerArray(markers=ms))

    def beam(self, i, seam, axis, length, r, ns):
        """A laser beam as a cone: its point on the seam, r wide at the window, `length` back along `axis`."""
        u = np.asarray(axis, float)
        v = np.cross(u, (0.0, 0.0, 1.0)) if abs(u[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        v /= np.linalg.norm(v)
        w = np.cross(u, v)
        m = Marker(ns=ns, id=i, type=Marker.TRIANGLE_LIST, action=Marker.ADD)
        m.header.frame_id, m.pose.orientation.w = 'world', 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.05, 0.8
        rim = [np.asarray(seam) + length * u + r * (math.cos(a) * v + math.sin(a) * w) for a in np.linspace(0, 2 * math.pi, 25)]
        for a, b in zip(rim[:-1], rim[1:]):
            m.points += [Point(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in (seam, a, b)]
        return m

    def laser_s1b(self, v):
        """The four beams at height v (0..1) of the seams, and the sign; None: off."""
        if v is None:
            self.proc.publish(MarkerArray(markers=[Marker(ns='s1b_beam', id=k, action=Marker.DELETE) for k in range(5)]))
            return
        z = self.top + SEAM_Z[0] + (SEAM_Z[1] - SEAM_Z[0]) * v
        ms = [self.beam(i, (self.x0 + sx * SEAM_X, sy * SEAM_Y, z), (-sx * math.sin(TILT), sy * math.cos(TILT), 0.0), WINDOW_S1B, 0.014, 's1b_beam')
              for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))]
        self.proc.publish(MarkerArray(markers=ms + [self.sign('s1b_beam', 4, (self.x0, 0.0, self.top + 0.70))]))

    @staticmethod
    def sign(ns, i, xyz):
        m = Marker(ns=ns, id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text='LASER\nON')
        m.header.frame_id = 'world'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in xyz)
        m.pose.orientation.w, m.scale.z = 1.0, 0.08
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.15, 0.1, 1.0
        return m

    @staticmethod
    def sweep(draw, a, b, seconds, n=12):
        for i in range(1, n + 1):
            draw(a + (b - a) * i / n)
            time.sleep(seconds / n)

    # -- S1: the cell buffer ------------------------------------------------------------------
    def start_buffer(self):
        """Order the twelve cells on the ring and bring the first. on_step: run_parts' callback for the module."""
        b = self.buffer
        a0 = b.angle
        b.start_module()
        self.sweep(self.draw_ring, a0, b.angle, 0.5)
        state = dict(k=0, away=0.0, swap=0.0, wait=0.0, thread=None)

        def turn(a0, steps, pocket):
            a = a0
            for d, s in steps:
                if d == 'load':
                    time.sleep(s)
                    self.on_ring.add(pocket)
                    self.draw_ring(a)
                else:
                    self.sweep(self.draw_ring, a, a + d, s, n=8)
                    a += d

        def on_step(name, label, dur):
            if label == 'LIN to pick' and name.startswith('cell_'):
                self.on_ring.discard(int(b.order[state['k']]))
                self.draw_ring(b.angle)
            state['away'] += dur
            if label == 'PTP to pick_above' and state['k'] and name.startswith('cell_'):
                state['wait'] += max(0.0, state['swap'] - state['away'])
            if label == 'LIN up with part' and name.startswith('cell_'):
                a0, pocket = b.angle, int(b.order[state['k']])
                steps, state['swap'] = b.swap(state['k'])
                state.update(k=state['k'] + 1, away=0.0)
                if state['thread']:
                    state['thread'].join()
                state['thread'] = threading.Thread(target=turn, args=(a0, steps, pocket), daemon=True)
                state['thread'].start()
        return on_step, state

    # -- S1b: squeeze, side plates, weld --------------------------------------------------------
    def on_safety_event(self, m):
        """Somebody presses the e-stop, asks for a door, ... The logic answers at once, whatever the job is doing."""
        with self.il_lock:
            if self.st == 's4b' and m.data == 'door_unlock_request' and self.lock.locked() and self.il.motion:
                self.want_in = True
                self.get_logger().info('door_unlock_request: once this module is done')
                return
            was, known = self.il.laser, self.il.do(m.data)
            if was and not self.il.laser:
                self.laser_s1b(None) if self.st == 's1b' else self.beam_s4b(False)
            if self.st == 's4b' and not self.il.motion:
                self.stop_pub.publish(String(data='stop'))
            why = ', '.join(self.il.blocked_by(self.il.cell.trips)) or 'nothing tripped'
        self.get_logger().info(f'{m.data}: {"" if known else "can not happen now; "}laser {"ON" if self.il.laser else "off"}; {why}')

    # -- S4b: the GP25's safety unit, played from its joint states, and the weld job ---------------
    def watch_arm(self, m):
        """100 times a second: does the arm move, and where does it stand? Also the clock of the safety PLC."""
        d = dict(zip(m.name, m.position))
        q, now = np.array([d[j] for j in self.jnames]), time.monotonic()
        with self.il_lock:
            il = self.il
            if self.q_ref is None:
                self.q_ref = q
            if np.abs(q - self.q_ref).max() > STILL_RAD:
                self.q_ref, self.t_moved, self.started = q, now, True
                if il.s.still:
                    self.get_logger().error('the arm moves without permission')
                if not il.motion:
                    self.stop_pub.publish(String(data='stop'))            # again until it stands: the first may have come before the move
            elif not il.s.still and self.started and now - self.t_moved >= LI.STILL_S:
                il.do('robot_holds' if self.in_weld_zone(q) else 'robot_parks')
            il.wait(1)
            if il.s.lock != self.lamp:
                self.draw_s4b()

    def in_weld_zone(self, q):
        p, R = self.gp25.tcp_at(q)                                    # the focus; its z = down the beam
        turn = P.LC.D.rz(math.pi / 2)                                 # the base faces the line (line_layout.xacro)
        x, y, z = self.base + turn @ p - (self.x0, 0.0, self.top + W.WELD_Z)
        lx, ly, lz, tilt = WELD_ZONE
        return abs(x) <= lx and abs(y) <= ly and abs(z) <= lz and R[2, 2] <= -math.cos(tilt)

    def weld(self, i, p, t):
        """Weld i with the arm at its pose (run_welds), or the rest of it after a trip. Returns (machine time s, done)."""
        il, h, lit, end, last = self.il, self.held, False, time.monotonic() + 3.0, time.monotonic()
        before = h['share']
        h['next'], h['t'] = i, t
        with self.il_lock:
            il.do('request_off', 'request_on')
        while h['share'] < 1.0:
            time.sleep(0.005)
            now = time.monotonic()
            with self.il_lock:                                            # a trip can't fall between the look and the beam
                if il.laser:
                    if not lit:
                        self.beam_s4b(True)
                    else:
                        h['share'] += (now - last) / W.DWELL_S
                    lit = True
                elif lit or il.blocked_by(il.cell.trips) or now > end:
                    break
            last = now
        with self.il_lock:
            self.why = il.blocked_by()
            il.do('request_off')
            self.beam_s4b(False)
        spent = LI.STILL_S + W.DWELL_S * (min(h['share'], 1.0) - before)
        if i == h['from']:                                                # the first weld also waits for the shutters
            spent += 0.0 if h['resumed'] else max(0.0, LI.SHUTTER_S - PLATE_S - t)
        if h['share'] < 1.0:
            return spent, False
        self.dot(i, p)
        h['next'], h['share'] = i + 1, 0.0
        if h['next'] == len(W.HOLDS):
            self.open_shutters()                                          # they open while the arm goes home
        return spent, True

    def open_shutters(self):
        def run():
            with self.il_lock:
                self.il.do('shutter_in_open_req', 'shutter_out_open_req')
            while self.il.s.sh_in or self.il.s.sh_out:                    # the laser has to be off for T_OFF first
                time.sleep(0.005)
            self.sweep(lambda v: self.draw_s4b(shut=v), 1.0, 0.0, LI.SHUTTER_S)
        self.opening = threading.Thread(target=run, daemon=True)
        self.opening.start()

    def close_shutters(self):
        self.sweep(lambda v: self.draw_s4b(shut=v), 0.0, 1.0, LI.SHUTTER_S)
        with self.il_lock:
            self.il.do('shutters_close')

    def busbar_welds(self, module_id):
        """One module through S4b. Returns (ok, motion s, process s, OMPL fallbacks, moves, message)."""
        il = self.il
        refuse = lambda why: (False, 0.0, 0.0, 0, 0, f'NOT WELDED, nothing moved: {why}')  # noqa: E731
        why = il.blocked_by(il.cell.trips)
        if self.held and self.held['module'] != module_id:
            why.append(f'{self.held["module"]} is still under the press plate')
        if why:
            return refuse(', '.join(why))
        process = 0.0
        if self.held:
            self.held['resumed'] = True
        else:
            points, aim_msg = self.weld_points(module_id)
            if points is None:
                return refuse(aim_msg.removeprefix('NOT WELDED: '))
            self.mv.apply(world=self.scene())
            self.points = points
            self.held = dict(module=module_id, aim=aim_msg, next=0, share=0.0, t=0.0, resumed=False)
            with self.il_lock:
                il.do('clamp')
            threading.Thread(target=self.close_shutters, daemon=True).start()
            self.sweep(lambda v: self.draw_s4b(up=v), 1.0, 0.0, PLATE_S)  # press the busbars down
            process = PLATE_S
        h = self.held
        h['from'], h['t'], self.why = h['next'], 0.0, []
        ok, motion, welding, fallbacks, worst, moves, _ = W.run_welds(self.mv, self.x0, self.top, log=self.get_logger().info, weld=self.weld,
                                                                      start=h['next'], may=lambda: il.motion)
        process += welding
        if not ok:
            why = self.why or il.blocked_by(il.cell.trips) or ['the arm did not get there']
            cut = f' and {h["share"]:.0%} of the next' if h['share'] else ''
            return False, motion, process, fallbacks, moves, f'stopped after {h["next"]} of {len(W.HOLDS)} welds{cut}: {", ".join(why)}. The press plate stays down'
        self.opening.join()
        self.sweep(lambda v: self.draw_s4b(up=v), 0.0, 1.0, PLATE_S)
        with self.il_lock:
            il.do('unclamp')
        process += PLATE_S + max(0.0, LI.SHUTTER_S - PLATE_S - (motion - h['t']))      # the pallet waits for the shutter
        self.held = None
        self.clear_dots()                                                 # the pallet leaves
        self.mv.apply(remove=[o.id for o in self.scene()])
        return True, motion, process, fallbacks, moves, (
            f'{len(W.HOLDS)} welds with the cell interlocked{f", resumed at weld {h["from"] + 1}" if h["resumed"] else ""}, '
            f'worst focus error {worst:.3f} mm; {h["aim"]}')

    def on_load(self, m):
        """Somebody puts side plates into both channels from outside. The laser cell does not notice: no input of the
        interlock changes, and the laser stays as it is."""
        with self.il_lock:
            self.stock = min(STOCK, max(0, self.stock + m.data))
            self.draw_s1b()
        self.get_logger().info(f'{self.stock} side plates in each channel; laser {"ON" if self.il.laser else "off"}')

    def feed_plates(self):
        """One plate from each channel to its head. False: there is none."""
        with self.il_lock:
            if not self.stock:
                self.get_logger().warning('no side plates left: load them at the shelves')
                return False
            self.stock -= 1
        self.sweep(lambda v: self.draw_s1b(plates=True, feed=v), 0.0, 1.0, FEED_S)
        return True

    def start_feeding(self):
        self.feeder = threading.Thread(target=self.feed_plates, daemon=True)
        self.feeder.start()

    def side_plates(self, module_id):
        """One module through S1b. Returns (ok, seconds, message). Nothing lets go before the seams are made: the
        press opens only after them, and the stack then pulls on the side plates instead."""
        t, draw, il = S1B_S, self.draw_s1b, self.il
        why = il.blocked_by(il.cell.trips)
        if self.held and self.held[0] != module_id:
            why.append(f'{self.held[0]} is still in the press')
        if why:
            return False, 0.0, f'NOT WELDED, nothing moved: {", ".join(why)}'
        done, spent = self.held[1] if self.held else 0.0, 0.0
        if self.feeder:
            self.feeder.join()
        if not self.s1b['plates']:                                            # the channels were empty after the last job
            if not self.feed_plates():
                return False, 0.0, 'NOT WELDED, nothing moved: no side plates left, load them at the shelves'
            spent = FEED_S
        if not self.held:
            shut = lambda s: min(1.0, s / LI.SHUTTER_S)                       # noqa: E731  down by s seconds into the job
            self.sweep(lambda v: draw(back=1.0 - v, shut=shut(v * t['swing'])), 0.0, 1.0, t['swing'])
            self.sweep(lambda v: draw(open=1.0 - v, shut=shut(t['swing'] + v * t['close'])), 0.0, 1.0, t['close'])
            self.sweep(lambda v: draw(heads=v), 1.0, 0.0, t['heads'])
            spent += t['swing'] + t['close'] + t['heads']
            with self.il_lock:
                il.do('shutters_close', 'clamp', 'press_closes', 'plates_on')
        with self.il_lock:
            il.do('plates_on', 'request_off', 'request_on')                   # after a trip the heads grip again
        seam = [done]                                                         # how far up the four seams are made

        def weld(v):
            with self.il_lock:                                                # a trip can't fall between the look and the beam
                il.wait(1)
                if il.laser:
                    draw(z=v)
                    self.laser_s1b(v)
                    seam[0] = v
        self.sweep(weld, done, 1.0, t['weld'] * (1.0 - done))
        spent += t['weld'] * (seam[0] - done)
        with self.il_lock:
            why = il.blocked_by()
            il.do('request_off')
            self.laser_s1b(None)
        mm = 1e3 * (SEAM_Z[1] - SEAM_Z[0])
        if seam[0] < 1.0:
            msg = f'laser off at {seam[0] * mm:.0f} of {mm:.0f} mm of the seams: {", ".join(why) or "it was tripped"}. '
            if il.s.press:
                self.held = (module_id, seam[0])
                return False, spent, msg + 'The press still holds the stack'
            self.held = None                                                  # the stack sprang apart on unfinished seams
            with self.il_lock:
                il.wait()
                il.do('plates_off', 'shutter_in_open_req', 'shutter_out_open_req', 'unclamp')
            draw(heads=1.0, open=1.0, back=1.0, shut=0.0, plates=False)
            self.start_feeding()
            return False, spent, msg + 'The stack is no longer held: scrap the module'
        time.sleep(t['set'])
        with self.il_lock:
            il.wait()                                                         # the laser has been off for T_OFF by now
            il.do('press_open_request', 'plates_off', 'shutter_in_open_req', 'shutter_out_open_req', 'unclamp')
            opened = not (il.s.press or il.s.sh_in or il.s.sh_out)
        if not opened:
            return False, spent, 'the interlock did not release the press and the shutters'
        resumed, self.held = bool(self.held), None
        draw(plates='on')                                                     # they stay on the module
        up = lambda s: 1.0 - min(1.0, s / LI.SHUTTER_S)                       # noqa: E731
        self.sweep(lambda v: draw(heads=v, open=v, shut=up(v * t['open'])), 0.0, 1.0, t['open'])
        self.sweep(lambda v: draw(back=v, z=1.0 - 0.5 * v, shut=up(t['open'] + v * t['out'])), 0.0, 1.0, t['out'])
        draw(plates=False)                                                    # the pallet leaves with them
        self.start_feeding()                                                  # the next two, while the pallets change
        stretch, _ = SP.side_plates()
        return True, spent + t['set'] + t['open'] + t['out'], (
            f'stack squeezed to length, 2 side plates welded on (4 seams{f", resumed at {done * mm:.0f} mm" if resumed else ""}) '
            f'with the cell interlocked; they stretch {stretch:.3f} mm when the press opens')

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

    def fly(self, module_id):
        start = self.mv.joints()
        pts, wins = self.trajectory(start)
        self.light_start(module_id, wins)
        goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=joints(self.st)))
        for q, t in pts:
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in q], time_from_start=Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))))
        self.arm.wait_for_server()
        fut = self.arm.send_goal_async(goal, feedback_callback=self.light)
        rclpy.spin_until_future_complete(self.mv, fut)
        h = fut.result()
        if not h.accepted:
            return False, 0.0, 0.0, 'trajectory rejected'
        rf = h.get_result_async()
        rclpy.spin_until_future_complete(self.mv, rf)
        self.light_end()
        code = rf.result().result.error_code
        capture = sum(b - a for a, b, _ in wins)
        total = pts[-1][1]
        return code == 0, total - capture, capture, f'{len(self.plan["order"])} views, {len(pts)} points, error code {code}'

    # -- S3's light, drawn: the laser line on the module, and the surface it has passed over (scan_light.py) ----------
    def light_setup(self, module):
        """The module's surface at this stage, and the scanner's pose every LIGHT_S of every capture."""
        self.proc = self.create_publisher(MarkerArray, '/line/process', 50)
        folder, parts = LS.STAGE_PARTS[LS.STATIONS[self.st][2]]
        files = [Path(module) / 'vis' / folder / f'{p}.stl' for p in parts]
        tris = [SL.read_stl(f) / 1e3 for f in files if f.exists()] or [SL.box(LS.MODULE, (0, 0, LS.MODULE[2] / 2))]
        self.surface = np.vstack(tris + [SL.box(LS.PALLET, (0, 0, -LS.PALLET[2] / 2))])        # m, from the pallet top's middle
        ok, msg = wait_for_message(String, self.mv, f'/{self.st}/robot_description', time_to_wait=30.0,
                                   qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        robot, self.poses = URDF.from_xml_string(msg.data) if ok else None, []
        pts, wins = self.trajectory(self.home)
        for a, b, kind in wins if ok else []:
            tip = f'{self.st}_{"zivid_optical" if kind == "snapshot" else "ljx_laser"}'
            T = np.array([fk(robot, tip, dict(zip(joints(self.st), q))) for q in SL.samples(pts, a, b, LIGHT_S)])
            T[:, :3, 3] -= (self.stop_x(), 0.0, self.top)
            self.poses.append(T)
        self.shown, self.marks, self.wins = 0, [], []

    def mark(self, ns, i, kind, frame, scale, rgba, pts=(), colors=()):
        m = Marker(ns=f'{self.st}_{ns}', id=i, type=kind, action=Marker.ADD, frame_locked=True)
        m.header.frame_id, m.pose.orientation.w = frame, 1.0
        m.scale.x = m.scale.y = m.scale.z = float(scale)
        m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
        m.points = [Point(x=x, y=y, z=z) for x, y, z in np.asarray(pts, float).tolist()]
        m.colors = [ColorRGBA(r=r, g=g, b=b, a=1.0) for r, g, b in np.asarray(colors, float).tolist()]
        return m

    def light_off(self):
        return [Marker(ns=f'{self.st}_{ns}', id=0, action=Marker.DELETE) for ns in ('laser', 'laser_line', 'camera')]

    def light_start(self, module_id, wins):
        n = re.fullmatch(r'module_(\d+)', module_id)          # line_cycle's pallet: its TF frame moves with it
        self.ride = f'pallet_{n.group(1)}' if n else None
        self.scan_frame, self.scan_at = (self.ride, np.zeros(3)) if n else ('world', np.array([self.stop_x(), 0.0, self.top]))
        self.wins = [(a, b, kind, T) for (a, b, kind), T in zip(wins, self.poses)]
        self.done = [0] * len(self.wins)                     # how many of each sweep's lines are drawn
        self.wipe(self.marks)                                # the surface scanned in the job before
        self.marks = []

    def wipe(self, ids):
        self.proc.publish(MarkerArray(markers=self.light_off() + [Marker(ns=f'{self.st}_scan', id=i, action=Marker.DELETE) for i in ids]))

    def light_end(self):
        self.proc.publish(MarkerArray(markers=self.light_off()))
        if self.ride:
            threading.Timer(RIDE_S, self.wipe, (self.marks,)).start()
            self.marks = []

    def light(self, msg):
        """The controller says where in the flight it is, 20 times a second. A picture must not stop a job."""
        try:
            t = msg.feedback.desired.time_from_start
            self.draw_light(t.sec + t.nanosec * 1e-9)
        except Exception as e:                               # noqa: BLE001
            self.get_logger().error(f'laser line not drawn: {e!r}', once=True)

    def draw_light(self, t):
        watched = self.proc.get_subscription_count() > 0
        ms, on = [], False
        for k, (a, b, kind, T) in enumerate(self.wins):
            if t < a:
                break
            if kind == 'snapshot':
                if t < a + FLASH_S and watched:
                    on = True
                    ms.append(self.flash(T[0]))
                continue
            first, last = self.done[k], min(int((t - a) / LIGHT_S) + 1, len(T))
            self.done[k] = last
            if first == last or not watched:
                continue
            pts, rgb = [], []
            for i in range(first, last):
                u, z = SL.profile(self.surface, T[i])
                seen = SL.in_range(z)
                seen[1::2] = False                           # every second ray: 1 mm apart
                p = SL.points(u[seen], z[seen] - 0.0004)     # 0.4 mm towards the laser, so the surface does not hide them
                p = p @ T[i][:3, :3].T + T[i][:3, 3]
                pts.append(p + self.scan_at)
                rgb.append(SL.colour(p[:, 2]))
            pts, rgb = np.vstack(pts), np.vstack(rgb)
            if len(pts):
                self.shown += 1
                self.marks.append(self.shown)
                ms.append(self.mark('scan', self.shown, Marker.POINTS, self.scan_frame, 0.0018, (1, 1, 1, 1), pts, rgb))
            if t < b:
                on = True
                end = SL.points(u, np.minimum(z, SL.FAR))
                fan = np.stack([np.zeros_like(end[1:]), end[:-1], end[1:]], axis=1).reshape(-1, 3)
                lit = (z[:-1] < SL.FAR) & (z[1:] < SL.FAR) & (np.abs(end[1:, 2] - end[:-1, 2]) < 0.003)
                line = SL.points(u, np.minimum(z, SL.FAR) - 0.0008)
                laser = f'{self.st}_ljx_laser'
                ms += [self.mark('laser', 0, Marker.TRIANGLE_LIST, laser, 1.0, (0.40, 0.25, 1.0, 0.35), fan),
                       self.mark('laser_line', 0, Marker.LINE_LIST, laser, 0.0025, (0.80, 0.75, 1.0, 1.0),
                                 np.stack([line[:-1][lit], line[1:][lit]], axis=1).reshape(-1, 3))]
        if not on:
            ms += self.light_off()
        if watched:
            self.proc.publish(MarkerArray(markers=ms))

    def flash(self, T):
        """The camera's light: its field of view, from the camera down to the module."""
        z = SL.profile(self.surface, T, rays=3, slope=0.01)[1][1]
        d = z if np.isfinite(z) else 0.6
        c = [(sx * ZIVID_TAN[0] * d, sy * ZIVID_TAN[1] * d, d) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        return self.mark('camera', 0, Marker.TRIANGLE_LIST, f'{self.st}_zivid_optical', 1.0, (0.95, 0.97, 1.0, 0.30),
                         [p for i in range(4) for p in ((0, 0, 0), c[i], c[(i + 1) % 4])])

    # -- S3b -> S4b: where the copper is ---------------------------------------------------------
    def send_report(self, module_id):
        """What S3b measured of the busbars, and of where the module sits on the stop."""
        sim = A.simulated(module_id)
        r = DefectReport(module_id=module_id, stage='pre_weld', result=DefectReport.OK)
        r.header.stamp, r.header.frame_id = self.get_clock().now().to_msg(), 'module'

        def one(kind, i, pose):
            return Measurement(kind=kind, id=i, capture='simulated', seen=True, values=[
                KeyValue(key=k, value=float(v), unit=u) for k, v, u in zip(('dx', 'dy', 'dyaw_deg'), pose, ('mm', 'mm', 'deg'))])
        r.measurements = [one('busbars', str(i), b) for i, b in sim['s3b_bars'].items()] + [one('module', '', sim['s3b_module'])]
        self.report_pub.publish(r)
        return f'; busbars up to {max(math.hypot(b[0], b[1]) for b in sim["s3b_bars"].values()):.2f} mm off, sent to S4b'

    def on_report(self, r):
        if r.stage == 'pre_weld':
            self.reports[r.module_id] = r

    def weld_points(self, module_id):
        """(the 24 weld points, mm from the stop; message), or (None, why not)."""
        taught = A.aim()
        if not self.aimed:
            return taught, 'welded at the taught points (--no-aim)'
        r = self.reports.pop(module_id, None)
        if r is None:
            return None, 'NOT WELDED: no report from S3b for this module'
        bars, module = A.from_measurements(r.measurements)
        why = A.usable(bars, module)
        if why:
            return None, f'NOT WELDED: {why}'
        pts = A.aim(bars, module)
        reach = max(math.hypot(p[0] - A.CELL_X[k], p[1] - s * 57.5) for (k, s), p in pts.items()) + A.SEAM_L / 2
        if reach > A.FIELD / 2:
            return None, f'NOT WELDED: a seam would reach {reach:.1f} mm from the scanner axis (field {A.FIELD / 2})'
        sim = A.simulated(module_id)                         # the truth, to say how well it went (simulation only)
        was, now = A.score(sim, taught), A.score(sim, pts)
        return pts, f'aimed from S3b: worst weld {now[1]:.2f} mm off the busbar centreline (taught points: {was[1]:.2f}, limit 0.25)'

    # -- the job -----------------------------------------------------------------------------
    def execute(self, gh):
        with self.lock:
            t0 = time.time()
            res = StationJob.Result()
            fb = StationJob.Feedback(phase='working')
            gh.publish_feedback(fb)
            st = self.st
            if st in S3_STAGE:
                ok, motion, process, msg = self.fly(gh.request.module_id)
                res.moves, res.fallbacks = len(self.plan['order']) + 1, 0
                n_pts, bad = self.preflight_result
                ok &= bad == 0
                msg += f'; preflight {bad} of {n_pts} points in collision'
                if st == 's3b' and ok:
                    msg += self.send_report(gh.request.module_id)
            elif st == 's1b':
                ok, process, msg = self.side_plates(gh.request.module_id)
                motion = 0.0
            elif st == 's4b':
                ok, motion, process, res.fallbacks, res.moves, msg = self.busbar_welds(gh.request.module_id)
                with self.il_lock:
                    if self.want_in:                                       # it opens once the arm stands
                        self.want_in = not self.il.do('door_unlock_request')
            else:
                scene = self.scene()
                self.mv.apply(world=scene)
                process = 0.0
                layout = {'s1': 'gp7', 's4a': 'gp4a', 's5': 'gp4b'}[st]
                sizes = G4.COLLISION_SIZE if st != 's1' else None
                yaws = G4.PLACE_YAWS if st != 's1' else (math.pi, 0.0)
                on_step, buf = self.start_buffer() if st == 's1' else (None, None)
                ok, motion, fallbacks, placed, moves = P.run_parts(self.mv, layout, self.x0, self.d, self.top, self.home,
                                                                  sizes, log=lambda *_: None, home_each=(st != 's1'), place_yaws=yaws, on_step=on_step)
                msg = f'{len(placed)} parts placed'
                if st == 's1':
                    process = buf['wait']
                    now, was = self.buffer.worst_x()
                    msg += (f'; cells in order {[int(p) + 1 for p in self.buffer.order]}: worst {now:.2f} mm off along the line once '
                            f'squeezed (as they arrived: {was:.2f}); the arm waited {buf["wait"]:.2f} s for the buffer')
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

    def beam_s4b(self, on):
        """Beam and sign while the laser is on."""
        ms = [Marker(ns='s4b_beam', id=k, action=Marker.DELETE) for k in range(3)]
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
            ms = [cone, spot, self.sign('s4b_beam', 2, (self.x0 + 0.25, 0.45, 1.55))]
        self.proc.publish(MarkerArray(markers=ms))

    def dot(self, i, p):
        """Weld i is made."""
        dot = Marker(ns='s4b_welds', id=i, type=Marker.CYLINDER, action=Marker.ADD)
        dot.header.frame_id = 'world'
        wx, wy = self.points[W.HOLDS[i]]                     # the scanner's aim, not the arm's hold
        dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = float(self.x0 + wx / 1e3), float(wy / 1e3), float(p[2])
        dot.pose.orientation.w = 1.0
        dot.scale.x, dot.scale.y, dot.scale.z = 0.006, 0.006, 0.001
        dot.color.r, dot.color.g, dot.color.b, dot.color.a = 1.0, 0.6, 0.15, 1.0
        self.proc.publish(MarkerArray(markers=[dot]))

    def clear_dots(self):
        self.proc.publish(MarkerArray(markers=[Marker(ns='s4b_welds', id=k, action=Marker.DELETE) for k in range(len(W.HOLDS))]))

    def scene(self):
        b, x0, top = P.box, self.x0, self.top
        if self.st == 's1':
            return [b('pallet', (0.405, 0.201, 0.020), (x0, 0.0, top - 0.010)),
                    b('cooling_plate', (0.355, 0.151, 0.004), (x0, 0.0, top + 0.002))] + P.pallet_pins(x0, top)
        if self.st == 's4b':
            return G4.module_scene(x0, top, 's5', pin_h=W.PIN_H)               # pre-weld = s5's boxes
        return G4.module_scene(x0, top, self.st)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('station')
    ap.add_argument('--no-aim', action='store_true', help='s4b: weld at the taught points')
    ap.add_argument('--module', type=Path, help='s3a/b/c: the module the drawn laser line lands on (as line_scene.py)')
    a, rest = ap.parse_known_args()
    rclpy.init(args=rest)
    n = Station(a.station, aimed=not a.no_aim, module=a.module)
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    try:
        ex.spin()
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
