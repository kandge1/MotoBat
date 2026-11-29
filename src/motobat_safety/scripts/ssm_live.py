#!/usr/bin/python3
"""Speed and separation monitoring at S3a, run live on ROS and checked. (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py stations:=s3a jobs:=true
    ros2 run motobat_safety ssm_live.py [--out data/safety/ssm_live.json]

Per run: ssm_supervisor.py starts (its own process: the scanner and the robot's safety unit), a
person walks one of 3.5's scenarios on /s3a/person (100 Hz; after 3.5's 16 s window they walk back
out at the same speed, so the job can end), and S3a's station server flies its real inspection job
(the pre-busbar plan through inspector_arm_controller, now speed-scaled). Recorded: the person,
/s3a/ssm/state (zones, factor) and /s3a/joint_states (the arm as the mock hardware reports it).

Verdict (3.5's rule, on what the ROS graph actually did): SAFE if the arm's joints are at rest
before the person is within C + Z_S of the restricted space. At rest: every joint moved less than
1e-6 rad over 30 ms. Also measured: the delay from the person crossing the stop field's edge to the
factor first dropping (3.5 budgeted T_R = 120 ms) and to the arm at rest (T_R + T_S = 0.62 s from
full speed), the closest the person came to any robot link, and the job's time against the empty
aisle. Each run's numpy prediction (ssm_sim.run, same scenario and fields) is printed beside it.
Runs: walk_in core (warning field OFF: the safety case), walk_in network, stand and pass_by for both
(as operated, availability); control: walk_in core with the stop field 20 % short must be UNSAFE.
"""
import argparse
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ssm  # noqa: E402
import ssm_sim as SS  # noqa: E402
from ssm_supervisor import REACH  # noqa: E402
from motobat_interfaces.action import StationJob  # noqa: E402

JOINTS = [f's3a_joint_{j}' for j in ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')]
STAGE = 'pre_busbar'                      # S3a's job on the line
WINDOW = 16.0                             # s, 3.5's scenario length
RUNS = [('walk_in', 'core', 1.0, False), ('walk_in', 'network', 1.0, True),
        ('stand', 'core', 1.0, True), ('stand', 'network', 1.0, True),
        ('pass_by', 'core', 1.0, True), ('pass_by', 'network', 1.0, True),
        ('walk_in', 'core', 0.8, False)]   # the control


def person_xy(scenario, y_rs, t):
    """3.5's path for the first WINDOW s, then back out to the aisle at K."""
    ts, P = SS.person_path(scenario, y_rs, WINDOW)
    if t <= ts[-1]:
        return np.array([np.interp(t, ts, P[:, 0]), np.interp(t, ts, P[:, 1])])
    K = ssm.K_APPROACH / 1e3
    x, y = P[-1]
    if scenario == 'pass_by':
        return np.array([x + K * (t - ts[-1]), y])
    return np.array([x, min(y + K * (t - ts[-1]), 4.6)])


class Live(Node):
    def __init__(self):
        super().__init__('ssm_live')
        self.pub = self.create_publisher(PointStamped, '/s3a/person', 10)
        self.js, self.state = [], []
        self.create_subscription(JointState, '/s3a/joint_states', self.on_js, 100)
        self.create_subscription(Float64MultiArray, '/s3a/ssm/state', self.on_state, 100)
        self.job = ActionClient(self, StationJob, '/s3a/station_job')
        self.scenario, self.t0, self.y_rs = None, None, None
        self.create_timer(0.01, self.walk)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        if self.t0 is not None:
            d = dict(zip(m.name, m.position))
            self.js.append((self.now() - self.t0, [d[j] for j in JOINTS]))

    def on_state(self, m):
        if self.t0 is not None:
            self.state.append((self.now() - self.t0, list(m.data)))

    def walk(self):
        if self.scenario is None:
            return
        t = 0.0 if self.t0 is None else self.now() - self.t0
        xy = person_xy(self.scenario, self.y_rs, t)
        m = PointStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.point.x, m.point.y = float(xy[0]), float(xy[1])
        self.pub.publish(m)


def analyse(rec, scenario, variant, shrink, warning, corridor, des, pts_fn, job_s):
    t_js = np.array([t for t, _ in rec.js])
    q = np.array([v for _, v in rec.js])
    st = np.array([[t] + v for t, v in rec.state])
    tt = np.arange(0.0, WINDOW, 0.01)
    P = np.array([person_xy(scenario, corridor[2], t) for t in tt])
    depth = P[:, 1] - 0.1 - corridor[2]
    zones = np.array([SS.zone_of(p, variant, corridor, des, shrink, warning) for p in P])
    reach_limit = (des.C + des.z_s) / 1e3
    danger = np.nonzero(depth <= reach_limit)[0]
    t_danger = tt[danger[0]] if len(danger) else np.inf
    cross = np.nonzero(zones == 2)[0]
    t_cross = tt[cross[0]] if len(cross) else np.inf
    # at rest: every joint moves < 1e-6 rad over 30 ms, from the first such sample after the crossing
    t_rest = np.inf
    if np.isfinite(t_cross):
        for i in range(len(t_js)):
            if t_js[i] < t_cross:
                continue
            j = np.searchsorted(t_js, t_js[i] + 0.03)
            if j < len(t_js) and np.abs(q[j] - q[i]).max() < 1e-6:
                t_rest = t_js[i]
                break
    t_drop = np.inf
    if np.isfinite(t_cross) and len(st):
        k = np.nonzero((st[:, 0] >= t_cross) & (st[:, 4] < 1.0 - 1e-9))[0]
        t_drop = st[k[0], 0] if len(k) else np.inf
    sep = np.inf
    for i in range(0, len(t_js), 10):
        if t_js[i] > WINDOW:
            break
        p = person_xy(scenario, corridor[2], t_js[i])
        sep = min(sep, float(np.min(np.linalg.norm(pts_fn(q[i]) - p, axis=1))))
    safe = (t_rest <= t_danger) if np.isfinite(t_danger) else True
    return dict(scenario=scenario, variant=variant, shrink=shrink, warning=warning, safe=bool(safe),
                margin_s=float(t_danger - t_rest) if np.isfinite(t_danger) else None,
                t_cross=float(t_cross), t_factor_drop=float(t_drop), t_rest=float(t_rest), t_danger=float(t_danger),
                drop_delay_s=float(t_drop - t_cross) if np.isfinite(t_drop) else None,
                rest_delay_s=float(t_rest - t_cross) if np.isfinite(t_rest) else None,
                min_sep_m=sep, job_s=job_s)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', type=Path, default=SS.REPO / 'data/safety/ssm_live.json')
    ap.add_argument('--runs', type=int, default=len(RUNS), help='first N runs only')
    a = ap.parse_args()
    des = ssm.Design()
    rs, corridor = SS.geometry(str(REACH), des)
    pts_fn = SS.robot_points_fn()
    track = SS.plan_track(str(REACH), STAGE)
    rclpy.init()
    n = Live()
    n.y_rs = corridor[2]
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    if not n.job.wait_for_server(timeout_sec=120):
        sys.exit('/s3a/station_job not available: ros2 launch motobat_bringup line.launch.py stations:=s3a jobs:=true')
    rows = []
    print(f'S3a, {STAGE} plan; reach limit C + Z_S = {(des.C + des.z_s) / 1e3:.3f} m; T_R {des.t_r * 1e3:.0f} ms, T_S {des.t_s_full} s')
    print('| scenario | variant | SAFE | margin (live / numpy) | crossing -> factor drops | crossing -> at rest | '
          'closest to a link | job s (empty aisle 38.1: the banded plan, line run 29 Nov) |')
    print('|---|---|---|---|---|---|---|---|')
    for scenario, variant, shrink, warning in RUNS[:a.runs]:
        sup = subprocess.Popen([sys.executable, str(HERE / 'ssm_supervisor.py'), '--variant', variant, '--shrink', str(shrink)]
                               + ([] if warning else ['--no-warning']), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        end = time.time() + 30
        while time.time() < end and n.count_publishers('/s3a/ssm/state') == 0:
            time.sleep(0.1)
        time.sleep(1.0)
        n.js, n.state, n.t0 = [], [], None
        n.scenario = scenario
        time.sleep(0.3)                                    # the supervisor sees the person far out first
        n.t0 = n.now()
        fut = n.job.send_goal_async(StationJob.Goal(module_id=f'ssm_{scenario}_{variant}', stage=STAGE))
        while not fut.done():
            time.sleep(0.05)
        rf = fut.result().get_result_async()
        while not rf.done():
            time.sleep(0.05)
        job_s = n.now() - n.t0
        n.scenario = None
        sup.terminate()
        sup.wait(timeout=10)
        r = analyse(n, scenario, variant, shrink, warning, corridor, des, pts_fn, job_s)
        p = SS.run(scenario, variant, rs, corridor, track, pts_fn, shrink=shrink, warning=warning)
        r.update(numpy_margin_s=p['margin_s'], numpy_t_rest=p['t_rest'], job_ok=bool(rf.result().result.ok))
        rows.append(r)
        fmt = lambda v: '-' if v is None or not np.isfinite(v) else f'{v:.2f} s'  # noqa: E731
        label = f'{variant}' + (' (20 % short)' if shrink < 1 else '') + ('' if warning or variant == 'network' else ', warning off')
        print(f'| {scenario} | {label} | {"yes" if r["safe"] else "NO"} | {fmt(r["margin_s"])} / {fmt(p["margin_s"])} | '
              f'{fmt(r["drop_delay_s"])} | {fmt(r["rest_delay_s"])} | {r["min_sep_m"]:.2f} m | {job_s:.1f} |', flush=True)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(rows, indent=1))
    ok = all(r['safe'] and r['job_ok'] for r in rows if r['shrink'] == 1.0) and all(not r['safe'] for r in rows if r['shrink'] < 1)
    print('PASS' if ok else 'FAIL', f'({a.out})')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
