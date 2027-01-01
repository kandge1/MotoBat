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
            a simulated module's plus S3b's real measured accuracy (weld_aim.simulated)
  s4a       GP4: busbar carrier (gp4_check's parts, layout 'gp4a')
  s4b       GP25: 24 weld holds with 0.25 s of scanning each (welder_check.run_welds, hold=True). For
            RViz (/line/process, 3 Dec) each hold draws the beam from the scanner window to the focus,
            a 'LASER ON' sign over the enclosure, and leaves a weld dot; the beam is a picture only
            (the 1070 nm fibre laser is invisible, and its galvo pattern is defectgen's). The press plate
            comes down on the busbars first and lifts after the last weld (PLATE_S each way).
            The scanner aims each weld where S3b saw the copper (weld_aim.py); without a report for the
            module it refuses to weld. --no-aim: taught points (S4b started on its own, without S3b)
  s5        GP4: CMC, then cover (layout 'gp4b')

The module as it reaches each floor station is in that station's planning scene for the job (the
same boxes the checks use) and leaves with the pallet. Times: motion_s from the executed
trajectories (machine time, accelerations A); process_s for capture or scanning; wall_s includes
planning. The moving parts of the presses and the cell buffer are markers on /line/tools (latched). Not modelled: gripper close/open and vacuum times (A: 0), as in 3.1-3.3b.
"""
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
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Point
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
from cell_buffer import STEP, CellBuffer  # noqa: E402

ROOT = Path(os.environ.get('MOTOBAT_ROOT', HERE.parents[2]))
REACH = ROOT / 'data/reach/p29_s1_fixed_band/reach.json'   # the 2.9 plan re-planned with --band 0.9 (refine group 4)
J6 = ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')
# S1b, s (A): press arms in, shoes closed at 3 kN, side plates on, 80 mm seams at 100 mm/s (defectgen's assumed weld
# speed) on all four corners at once, a moment to set, everything opens, arms out: 4.5 s in all
S1B_S = dict(swing=0.8, close=0.7, heads=0.5, weld=0.8, set=0.2, open=0.7, out=0.8)
STOCK, FEED_S = 200, 1.0                          # side plates a channel holds (0.30 m of it, 29 kg); s for one to slide to its head (A)
CH_X, PLATE_T, QUEUE_Y = -0.460, 0.0015, 0.154    # m: the channels' middle, a plate's thickness, the inner face of the next one (tools/line_cad.py)
SHUTTER = (0.02, 0.34, 0.27)                      # m: S1b's roller shutters, in the pallet openings above the belt (z 0.83-1.10)
PLATE_S = 0.5                                     # s: the S4b press plate down, and up again (A)
PRESS_BACK, PRESS_OPEN, PLATE_LIFT, HEAD_BACK = 0.245, 0.005, 0.040, 0.080     # m (tools/line_cad.py)
SEAM_X, SEAM_Y, SEAM_Z, TILT, WINDOW_S1B = 0.1724, 0.0755, (0.014, 0.094), math.radians(20), 0.200    # m (same file)
RING_R = 0.174                                    # m, line_layout.xacro ring_r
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
    def __init__(self, st, aimed=True):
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
                self.draw_plate(1.0)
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

    def draw_plate(self, up):
        self.tools.publish(MarkerArray(markers=[self.tool(0, 's4b_press_plate', (self.x0, 0.0, self.top + PLATE_LIFT * up))]))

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
            was, known = self.il.laser, self.il.do(m.data)
            if was and not self.il.laser:
                self.laser_s1b(None)
            why = ', '.join(self.il.blocked_by(self.il.cell.trips)) or 'nothing tripped'
        self.get_logger().info(f'{m.data}: {"" if known else "can not happen now; "}laser {"ON" if self.il.laser else "off"}; {why}')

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
                ok, motion, process, msg = self.fly()
                res.moves, res.fallbacks = len(self.plan['order']) + 1, 0
                n_pts, bad = self.preflight_result
                ok &= bad == 0
                msg += f'; preflight {bad} of {n_pts} points in collision'
                if st == 's3b' and ok:
                    msg += self.send_report(gh.request.module_id)
            elif st == 's1b':
                ok, process, msg = self.side_plates(gh.request.module_id)
                motion = 0.0
            else:
                scene = self.scene()
                self.mv.apply(world=scene)
                process = 0.0
                points, aim_msg = self.weld_points(gh.request.module_id) if st == 's4b' else (None, '')
                if st == 's4b' and points is None:
                    ok, motion, fallbacks, placed, moves, msg = False, 0.0, 0, [], 0, aim_msg
                elif st == 's4b':
                    self.points = points
                    self.sweep(self.draw_plate, 1.0, 0.0, PLATE_S)          # press the busbars down
                    ok, motion, process, fallbacks, worst, moves = W.run_welds(self.mv, self.x0, self.top, hold=True,
                                                                               log=self.get_logger().info,
                                                                               on_hold=self.laser)
                    self.sweep(self.draw_plate, 0.0, 1.0, PLATE_S)
                    process += 2 * PLATE_S
                    self.laser(None, None, False)                          # the pallet leaves: clear the dots
                    placed, msg = [], f'24 holds, worst focus error {worst:.3f} mm; {aim_msg}'
                else:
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
            arr.markers = [cone, spot, self.sign('s4b_beam', 2, (self.x0 + 0.25, 0.45, 1.55))]
        else:
            arr.markers = [Marker(ns='s4b_beam', id=k, action=Marker.DELETE) for k in range(3)]
            if i is None:
                arr.markers += [Marker(ns='s4b_welds', id=k, action=Marker.DELETE) for k in range(len(W.HOLDS))]
            else:
                dot = Marker(ns='s4b_welds', id=i, type=Marker.CYLINDER, action=Marker.ADD)
                dot.header.frame_id = 'world'
                wx, wy = self.points[W.HOLDS[i]]                     # the scanner's aim, not the arm's hold
                dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = float(self.x0 + wx / 1e3), float(wy / 1e3), float(p[2])
                dot.pose.orientation.w = 1.0
                dot.scale.x, dot.scale.y, dot.scale.z = 0.006, 0.006, 0.001
                dot.color.r, dot.color.g, dot.color.b, dot.color.a = 1.0, 0.6, 0.15, 1.0
                arr.markers = arr.markers + [dot]
        self.proc.publish(arr)

    def scene(self):
        b, x0, top = P.box, self.x0, self.top
        if self.st == 's1':
            return [b('pallet', (0.405, 0.201, 0.020), (x0, 0.0, top - 0.010)),
                    b('cooling_plate', (0.355, 0.151, 0.004), (x0, 0.0, top + 0.002))] + P.pallet_pins(x0, top)
        if self.st == 's4b':
            return G4.module_scene(x0, top, 's5', pin_h=W.PIN_H)               # pre-weld = s5's boxes
        return G4.module_scene(x0, top, self.st)


def main():
    st = sys.argv[1]
    rest = [a for a in sys.argv[2:] if a != '--no-aim']
    rclpy.init(args=rest)
    n = Station(st, aimed='--no-aim' not in sys.argv)
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    try:
        ex.spin()
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
