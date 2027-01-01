#!/usr/bin/python3
"""The line controller: pallets indexed through all eight stops, every job executed. (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py jobs:=true        (seven arms, S1b's press unit, their station servers)
    ros2 run motobat_coordination line_cycle.py [--pallets 4] [--out data/line/cycle.json]

Live: line_model.Line decides who moves when (WAIT and STOP per station, one pallet per position;
a pallet leaves a stop when its station's StationJob result says the arm is home). Pallet travel
runs on the wall clock at the conveyor speed; every job runs on its arm through its own move_group
or controller (station_server.py), so stations work at the same time on different pallets. The
pallets are broadcast on TF (pallet_<n>, under world) for RViz.

Line-scan gates: S2 (gate_x in line_layout.xacro) before S3a, gate_s3b_x before S3b, gate_s3c_x
before S3c. The chosen inspection plan (2.9 variant s1, user 26 Nov) credits a fixed line-scan pass
at every stage (module_spec.md §11: "S2 and S3 inspect the same module at the same stage"); the
last two are in the URDF since refine group 4 (before that, only in this timing, at S2's distance).

S1b and S4b have no queue place (NO_WAIT): each is in a laser enclosure, and a pallet waiting 0.5 m upstream
would stand in the doorway its shutter has to close (found 1 Jan 2027; S4b had one until then).

Then the same rules are replayed in machine time with each job's measured motion + process time
(the time a real line would take: a production robot replays taught paths, it does not plan between
pallets). Reported: the line cycle (steady-state gap between modules leaving S5), the lead time per
module, each station's job time and its share of the cycle, against the 59 s automated-line takt
(2.7, PIA Group, S); at 18 m/min (S, the TS 2plus's fastest) and 12 m/min.
"""
import argparse
import json
import re
import threading
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

import line_model as M
from motobat_interfaces.action import StationJob

ORDER = ('s1', 's1b', 's3a', 's4a', 's3b', 's4b', 's3c', 's5')
NO_WAIT = ('s1b', 's4b')
STAGE = {'s1': 'pre_busbar', 's1b': 'pre_busbar', 's3a': 'pre_busbar', 's4a': 'pre_busbar', 's3b': 'pre_weld', 's4b': 'pre_weld',
         's3c': 'post_weld', 's5': 'post_weld'}
TAKT_S = 59.0          # automated module line (2.7: PIA Group reference line, S)


def layout():
    """Stops and gates from line_layout.xacro (one source for the URDF and the line controller)."""
    text = (Path(get_package_share_directory('motobat_description')) / 'urdf/line_layout.xacro').read_text()
    prop = {m.group(1): float(m.group(2)) for m in re.finditer(r'name="(\w+)"\s+value="([-\d.]+)"', text)}
    stops = [(st, prop[f'{st}_datum_x']) for st in ORDER]
    pallet_top = prop.get('pallet_top_z', 0.9)
    gates = [prop['gate_x'], prop['gate_s3b_x'], prop['gate_s3c_x']]
    return stops, gates, pallet_top


class Controller(Node):
    def __init__(self, line, pallet_top):
        super().__init__('line_controller')
        self.line, self.z = line, pallet_top
        self.lock = threading.Lock()
        self.jobs = {st: ActionClient(self, StationJob, f'/{st}/station_job') for st in ORDER}
        self.tf = TransformBroadcaster(self)
        self.results = []                                 # (station, pallet, StationJob.Result, start, end)
        self.t0 = None

    def now(self):
        return time.monotonic() - self.t0

    def start_job(self, st, pid, pos):
        t = self.now()
        fut = self.jobs[st].send_goal_async(StationJob.Goal(module_id=f'module_{pid}', stage=STAGE[st]))

        def accepted(f):
            h = f.result()
            if not h.accepted:
                self.get_logger().error(f'{st}: job for pallet {pid} rejected')
                return
            h.get_result_async().add_done_callback(lambda rf: self.finished(st, pid, pos, t, rf.result().result))
        fut.add_done_callback(accepted)

    def finished(self, st, pid, pos, t_start, res):
        with self.lock:
            t = self.now()
            self.line.job_done(pos, t)
            self.results.append(dict(station=st, pallet=pid, ok=res.ok, motion_s=res.motion_s, process_s=res.process_s,
                                     wall_s=res.wall_s, moves=res.moves, fallbacks=res.fallbacks, start=t_start, end=t,
                                     message=res.message))
            self.get_logger().info(f'pallet {pid} {st}: {"ok" if res.ok else "FAIL"} {res.motion_s + res.process_s:.1f} s '
                                   f'machine, {res.wall_s:.1f} s wall ({res.message})')

    def broadcast(self):
        msgs = []
        for p in self.line.pallets:
            m = TransformStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id, m.child_frame_id = 'world', f'pallet_{p.pid}'
            m.transform.translation.x = float(self.line.x_of(p, self.now()))
            m.transform.translation.z = float(self.z)
            m.transform.rotation.w = 1.0
            msgs.append(m)
        if msgs:
            self.tf.sendTransform(msgs)

    def run(self):
        for st, c in self.jobs.items():
            if not c.wait_for_server(timeout_sec=120):
                raise SystemExit(f'/{st}/station_job not available: launch line.launch.py jobs:=true')
        self.t0 = time.monotonic()
        while True:
            with self.lock:
                starts = self.line.advance(self.now())
                for st, pid, pos in starts:
                    self.start_job(st, pid, pos)
                self.broadcast()
                if not self.line.pallets and self.line.n_entered == self.line.n_total:
                    return self.now()
            time.sleep(0.05)


def table(title, s, job):
    print(f'\n{title}: line cycle {s["cycle_s"]:.1f} s per module '
          f'({3600 / s["cycle_s"]:.0f} modules/h; takt {TAKT_S:.0f} s: {"fits" if s["cycle_s"] <= TAKT_S else "MISSES"}), '
          f'lead time {min(s["lead_s"]):.0f}-{max(s["lead_s"]):.0f} s')
    print('| station | job s | share of the cycle |')
    print('|---|---|---|')
    for st in ORDER:
        print(f'| {st} | {job[st]:.1f} | {s["utilisation"].get(st, float("nan")):.0%} |')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--pallets', type=int, default=4)
    ap.add_argument('--replay-pallets', type=int, default=12)
    ap.add_argument('--out', type=Path, default=Path('data/line/cycle.json'))
    a = ap.parse_args()
    stops, gates, top = layout()
    rclpy.init()
    n = Controller(M.Line(stops, gates, n_pallets=a.pallets, no_wait=NO_WAIT), top)
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    wall = n.run()
    res = n.results
    ok = all(r['ok'] for r in res) and len(res) == a.pallets * len(ORDER)
    live = M.summary(n.line, [(r['start'], 'job_start', r['station'], r['pallet']) for r in res]
                     + [(r['end'], 'job_end', r['station'], r['pallet']) for r in res], warmup=1)
    print(f'live: {a.pallets} pallets through {len(ORDER)} stations in {wall:.0f} s wall; {len(res)} jobs, '
          f'{sum(r["ok"] for r in res)} ok, {sum(r["fallbacks"] for r in res)} OMPL fallbacks')
    if a.pallets > 2:
        print(f'live cycle (wall clock, includes on-line planning): {live["cycle_s"]:.1f} s')
    machine = {st: [r['motion_s'] + r['process_s'] for r in sorted(res, key=lambda r: r['pallet']) if r['station'] == st]
               for st in ORDER}
    mean = {st: sum(v) / len(v) for st, v in machine.items()}
    report = dict(stops=stops, gates=gates, pallets=a.pallets, wall_s=wall, ok=ok, jobs=res, live_cycle_s=live['cycle_s'],
                  machine_job_s=mean, replay={})
    for label, speed in (('18 m/min', M.SPEED), ('12 m/min', 12 / 60)):
        line, ev = M.replay(stops, gates, mean, a.replay_pallets, speed=speed, no_wait=NO_WAIT)
        s = M.summary(line, ev, warmup=3)
        table(f'machine time, conveyor {label}', s, mean)
        report['replay'][label] = dict(cycle_s=s['cycle_s'], lead_s=s['lead_s'], utilisation=s['utilisation'])
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(report, indent=1))
    print(f'\n{"PASS" if ok else "FAIL"}  ({a.out})')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
