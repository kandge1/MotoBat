#!/usr/bin/python3
"""The line's static equipment, its pallets and the module building up on them, as RViz markers.
(2 Dec 2026; module meshes and the S4b laser 3 Dec)

    ros2 run motobat_bringup line_scene.py [--stops s1,s3a] [--module DIR]   (line.launch.py rviz:=true)

Equipment. Each station's robot model (RViz RobotModel on /<st>/robot_description) carries only that
station's own equipment, and the gates before S3b and S3c belong to no station. This draws the WHOLE
line from the full line model (motobat_line.urdf.xacro, expanded at start): the looks of every fixture
(conveyor, the three line-scan gates, the HC10DT frames, the laser enclosure, magazines, pedestals)
and a label at each station. Latched on /line/scene (MarkerArray, transient local).

Pallets and the module (/line/pallets, latched, sent when something changes). line_cycle.py
broadcasts each pallet as a TF frame pallet_<n> under world (origin = the pallet top); each gets a
pallet plate and the module as it stands at that point of the line, from a defectgen module's parts
(--module: a defectgen --out directory with light display copies in vis/, tools/module_meshes.py):

    before S1            cooling plate                S1 places the cells and end plates
    S1 .. S1b            + cells, pads, terminals,    (stacked)
                           end plates
    S1b .. S4a           + side plates                (pre_busbar)
    (every pallet also carries its two locating pins, tools/line_cad.py)
    S4a .. S4b           + carrier, busbars           (pre_weld)
    S4b .. S5            + welds                      (post_weld)
    after S5             + CMC, cover                 (finished; the cover drawn see-through)

A pallet shows the next stage once it leaves the station that builds it; while a station works, the
part its arm carries and the module boxes it plans around are the green planning-scene objects.
Without --module the module is a plain box. With --stops, a pallet also sits still at those stations'
stops (one station on its own: tools/station.py) showing the module as it arrives there, and as it
leaves once that station's job has succeeded (its /<st>/station_job action status).

Markers are frame-locked to the pallet frames, so they ride with TF; nothing is re-sent per frame.
"""
import argparse
import math
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

STATIONS = {  # station -> (layout property of its stop, label, module stage arriving, leaving)
    's1': ('s1_datum_x', 'S1 GP7 cells', 'base', 'stacked'),
    's1b': ('s1b_datum_x', 'S1b press+side-plates', 'stacked', 'pre_busbar'),
    's3a': ('s3a_datum_x', 'S3a HC10DT pre-busbar', 'pre_busbar', 'pre_busbar'),
    's4a': ('s4a_datum_x', 'S4a GP4 carrier', 'pre_busbar', 'pre_weld'),
    's3b': ('s3b_datum_x', 'S3b HC10DT pre-weld', 'pre_weld', 'pre_weld'),
    's4b': ('s4b_datum_x', 'S4b GP25 weld', 'pre_weld', 'welded'),
    's3c': ('s3c_datum_x', 'S3c HC10DT post-weld', 'welded', 'welded'),
    's5': ('s5_datum_x', 'S5 GP4 cover', 'welded', 'finished'),
}
BUILDERS = ('s1', 's1b', 's4a', 's4b', 's5')          # stations that change the module, in line order
GATES = {'gate_x': 'S2 gate', 'gate_s3b_x': 'gate S3b', 'gate_s3c_x': 'gate S3c'}
PALLET = (0.405, 0.201, 0.020)        # m (placer_check's pallet)
PINS = ((-0.195, -0.088), (0.195, -0.088))    # m, the pallet's locating pins (tools/line_cad.py)
PIN_MESH = 'package://motobat_description/meshes/line/pallet_pin.stl'
MODULE = (0.355, 0.151, 0.108)        # m, the module envelope (view_reach MODULE)

PRE_BUSBAR = ['cooling_plate', 'cells', 'pads', 'terminals_pos', 'terminals_neg', 'end_plates', 'side_plates']
STAGE_PARTS = {  # stage -> (defectgen stage folder the meshes come from, parts drawn)
    'base': ('pre_busbar', ['cooling_plate']),
    'stacked': ('pre_busbar', PRE_BUSBAR[:-1]),      # everything but the side plates
    'pre_busbar': ('pre_busbar', PRE_BUSBAR),
    'pre_weld': ('pre_weld', PRE_BUSBAR + ['carrier', 'busbars']),
    'welded': ('post_weld', PRE_BUSBAR + ['carrier', 'busbars', 'welds']),
    'finished': ('post_weld', PRE_BUSBAR + ['carrier', 'busbars', 'welds', 'cmc', 'cover']),
}
PART_RGBA = {
    'cooling_plate': (0.72, 0.74, 0.78, 1.0),    # aluminium
    'cells': (0.13, 0.33, 0.72, 1.0),            # cell wrap
    'pads': (0.08, 0.08, 0.08, 1.0),
    'terminals_pos': (0.82, 0.82, 0.85, 1.0),    # Al terminal
    'terminals_neg': (0.86, 0.47, 0.22, 1.0),    # Cu terminal
    'end_plates': (0.55, 0.56, 0.6, 1.0),
    'side_plates': (0.68, 0.7, 0.74, 1.0),
    'carrier': (0.1, 0.1, 0.1, 1.0),             # plastic busbar carrier
    'busbars': (0.93, 0.52, 0.27, 1.0),          # copper
    'welds': (1.0, 0.86, 0.35, 1.0),
    'fod': (1.0, 0.0, 0.0, 1.0),
    'cmc': (0.1, 0.5, 0.22, 1.0),                # PCB
    'cover': (0.8, 0.82, 0.86, 0.35),            # see-through, so the build stays visible
}


def colour(name):
    if name == 'conveyor':
        return (0.15, 0.15, 0.15, 1.0)
    if 'gate' in name:
        return (0.05, 0.05, 0.05, 1.0)
    if name.startswith(('s4b_roof', 's1b_roof')):
        return (1.0, 0.55, 0.1, 0.06)     # laser enclosure roof: nearly clear, the arm is seen through it
    if name.startswith(('s4b_wall', 's1b_wall')):
        return (1.0, 0.55, 0.1, 0.10)     # laser enclosure walls, see-through (the robot model draws them too)
    if '_channel_' in name:
        return (0.3, 0.5, 0.8, 0.45)      # S1b's plate channels, see-through: the plates in them are seen
    if '_fence_' in name:
        return (0.95, 0.80, 0.10, 0.25)
    if '_mag_' in name:
        return (0.3, 0.5, 0.8, 1.0)
    return (0.55, 0.55, 0.58, 1.0)


def layout_props():
    text = (Path(get_package_share_directory('motobat_description')) / 'urdf/line_layout.xacro').read_text()
    return {m.group(1): float(m.group(2)) for m in re.finditer(r'name="(\w+)"\s+value="([-\d.]+)"', text)}


def fixture_boxes():
    """(name, centre, size, mesh, yaw) of everything fixed to world in the full line model that has looks: a box
    (mesh None) or a mesh in mm (size None). Collision-only boxes are left out: a mesh draws them."""
    xin = Path(get_package_share_directory('motobat_description')) / 'urdf/motobat_line.urdf.xacro'
    with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
        subprocess.run(['xacro', str(xin), '-o', f.name], check=True)
        root = ET.parse(f.name).getroot()
    looks = {}
    for link in root.iter('link'):
        b, m = link.find('visual/geometry/box'), link.find('visual/geometry/mesh')
        if b is not None:
            looks[link.get('name')] = ([float(v) for v in b.get('size').split()], None)
        elif m is not None:
            looks[link.get('name')] = (None, m.get('filename'))
    out = []
    for j in root.iter('joint'):
        child = j.find('child').get('link')
        if j.find('parent').get('link') == 'world' and j.get('name').startswith('world-') and child in looks:
            xyz = [float(v) for v in j.find('origin').get('xyz', '0 0 0').split()]
            yaw = float(j.find('origin').get('rpy', '0 0 0').split()[2])
            out.append((child, xyz, *looks[child], yaw))
    return out


def box(ns, i, frame, centre, size, rgba):
    m = Marker(ns=ns, id=i, type=Marker.CUBE, action=Marker.ADD)
    m.header.frame_id = frame
    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in centre)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


def mesh(ns, i, frame, xyz, path, rgba):
    m = box(ns, i, frame, xyz, (0.001, 0.001, 0.001), rgba)              # the meshes are in mm
    m.type, m.mesh_resource = Marker.MESH_RESOURCE, path
    return m


def text(ns, i, xyz, s, height=0.09):
    m = Marker(ns=ns, id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=s.replace(' ', '\n'))
    m.header.frame_id = 'world'
    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in xyz)
    m.pose.orientation.w = 1.0
    m.scale.z = height
    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
    return m


class Scene(Node):
    def __init__(self, stops, module):
        super().__init__('line_scene')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/line/scene', latched)
        self.pal = self.create_publisher(MarkerArray, '/line/pallets', latched)
        prop = layout_props()
        self.top = prop.get('pallet_top_z', 0.9)
        self.stop_x = {st: prop[key] for st, (key, *_) in STATIONS.items()}
        self.module = module
        arr = MarkerArray()
        for i, (name, c, s, path, yaw) in enumerate(fixture_boxes()):
            m = box('fixtures', i, 'world', c, s, colour(name)) if path is None else mesh('fixtures', i, 'world', c, path, colour(name))
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            arr.markers.append(m)
        for i, (st, (key, label, *_)) in enumerate(STATIONS.items()):
            arr.markers.append(text('stations', i, (prop[key], -0.55, self.top + 1.25), label))
        for i, (key, label) in enumerate(GATES.items()):
            arr.markers.append(text('gates', i, (prop[key], 0.0, 1.78), label, 0.06))
        self.pub.publish(arr)
        self.get_logger().info(f'{len(arr.markers)} markers on /line/scene; module '
                               + (str(module) if module else 'drawn as a box (no --module)'))
        # what is drawn: key -> stage; keys 'park_<st>' (still, in world) and 'pallet_<n>' (TF frames)
        self.shown, self.ids = {}, {}
        self.parked = {st: STATIONS[st][2] for st in stops}
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        for st in stops:
            self.create_subscription(GoalStatusArray, f'/{st}/station_job/_action/status',
                                     lambda msg, st=st: self.on_status(st, msg), status_qos)
        self.buf = Buffer()
        self.tf = TransformListener(self.buf, self)
        self.create_timer(0.2, self.tick)

    def on_status(self, st, msg):
        if not msg.status_list:
            return
        last = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
        arrive, leave = STATIONS[st][2:]
        self.parked[st] = leave if last.status == GoalStatus.STATUS_SUCCEEDED else arrive

    def stage_at(self, x):
        """The module's stage on a pallet at x: built by every builder station it has left."""
        stage = 'base'
        for st in BUILDERS:
            if x > self.stop_x[st] + 0.02:
                stage = STATIONS[st][3]
        return stage

    def markers(self, key, frame, xyz, stage):
        ms = [box(key, 0, frame, (xyz[0], xyz[1], xyz[2] - PALLET[2] / 2), PALLET, (0.35, 0.3, 0.25, 1.0))]
        ms += [mesh(key, 100 + i, frame, (xyz[0] + x, xyz[1] + y, xyz[2]), PIN_MESH, (0.85, 0.85, 0.9, 1.0))
               for i, (x, y) in enumerate(PINS)]
        if self.module is None:
            ms.append(box(key, 1, frame, (xyz[0], xyz[1], xyz[2] + MODULE[2] / 2), MODULE, (0.2, 0.45, 0.9, 0.55)))
        else:
            folder, parts = STAGE_PARTS[stage]
            for j, part in enumerate(parts, start=1):
                path = self.module / 'vis' / folder / f'{part}.stl'
                if not path.exists():
                    continue
                m = Marker(ns=key, id=j, type=Marker.MESH_RESOURCE, action=Marker.ADD, mesh_resource=f'file://{path}')
                m.header.frame_id = frame
                m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in xyz)
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.001          # defectgen meshes are in mm
                m.color.r, m.color.g, m.color.b, m.color.a = PART_RGBA.get(part, (0.6, 0.6, 0.6, 1.0))
                ms.append(m)
        for m in ms:
            m.frame_locked = True
        return ms

    def tick(self):
        want = {f'park_{st}': ('world', (self.stop_x[st], 0.0, self.top), stage) for st, stage in self.parked.items()}
        frames = yaml.safe_load(self.buf.all_frames_as_yaml()) or {}
        for f in frames:
            if not f.startswith('pallet_'):
                continue
            try:
                t = self.buf.lookup_transform('world', f, Time(), timeout=Duration(seconds=0.0))
            except Exception:                                           # noqa: BLE001 (not in the buffer yet)
                continue
            age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds / 1e9
            if age > 2.0:                                                # line_cycle stopped sending it: left the line
                continue
            want[f] = (f, (0.0, 0.0, 0.0), self.stage_at(t.transform.translation.x))
        changed = {k for k, v in want.items() if self.shown.get(k) != v[2]} | (set(self.shown) - set(want))
        if not changed:
            return
        arr = MarkerArray()
        for key in sorted(changed):
            old = self.ids.pop(key, [])
            new = self.markers(key, *want[key]) if key in want else []
            arr.markers += new
            new_ids = {m.id for m in new}
            arr.markers += [Marker(ns=key, id=i, action=Marker.DELETE) for i in old if i not in new_ids]
            if key in want:
                self.ids[key] = sorted(new_ids)
                self.shown[key] = want[key][2]
            else:
                self.shown.pop(key, None)
        for key in set(want) - changed:                                  # latched: one message holds everything
            arr.markers += self.markers(key, *want[key])
        self.pal.publish(arr)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--stops', default='', help='comma list of stations to park a pallet and module at')
    ap.add_argument('--module', default='', help='defectgen --out directory with vis/ meshes (tools/module_meshes.py)')
    a, rest = ap.parse_known_args()
    stops = [s for s in a.stops.split(',') if s]
    bad = [s for s in stops if s not in STATIONS]
    if bad:
        sys.exit(f'unknown station(s) {bad}: one of {", ".join(STATIONS)}')
    module = Path(a.module).expanduser().resolve() if a.module else None
    if module is not None and not (module / 'vis').is_dir():
        print(f'line_scene: {module}/vis missing (tools/module_meshes.py); module drawn as a box', file=sys.stderr)
        module = None
    rclpy.init(args=rest)
    n = Scene(stops, module)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
