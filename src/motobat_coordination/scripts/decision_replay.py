#!/usr/bin/python3
"""Replay real dataset reports through the ROS decision node and check it agrees with the offline
rules. (task 3.4 refine)

    ros2 run motobat_coordination line_decision.py &
    decision_replay.py [--n 40] [--dataset ../MotoBat/data/dataset]

Takes every case decision_check.py counted as an escape, false stop or hold, plus random others, up to
--n per setup; converts each report with task 1.6's converter (motobat_interfaces test, to_msg),
publishes it on /line/defect_report, and compares the node's /line/decision with line_rules.decide on
the same JSON. PASS if every decision matches.
"""
import argparse
import json
import random
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node

from motobat_interfaces.msg import DefectReport, LineDecision

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / 'motobat_interfaces' / 'test'))
import decision_check as DC  # noqa: E402
import line_rules as R  # noqa: E402
from test_report_roundtrip import to_msg  # noqa: E402  (task 1.6's converter)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--n', type=int, default=40)
    ap.add_argument('--dataset', type=Path, default=HERE.parents[3] / 'MotoBat/data/dataset')
    a = ap.parse_args()
    rng = random.Random(0)
    picked = []
    for tier, folder, c in DC.cases(a.dataset):
        for setup in ('fixed', 'arm'):
            f = folder / f'{setup}.report.json'
            if f.exists():
                rep = json.loads(f.read_text())
                action, _ = R.decide(rep, c['stage'])
                o = DC.outcome(c['truth'], c['stage'], action)
                picked.append((o != 'right' or rng.random() < 0.05, f'{setup}:{c["family"]}/{c["name"]}', rep, action))
    picked = [p for p in picked if p[0]][:a.n]
    rclpy.init()
    n = Node('decision_replay')
    got = {}
    n.create_subscription(LineDecision, '/line/decision', lambda m: got.__setitem__(m.module_id, m.action), 10)
    pub = n.create_publisher(DefectReport, '/line/defect_report', 10)
    end = time.time() + 15
    while pub.get_subscription_count() == 0 and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    for _, mid, rep, _ in picked:
        pub.publish(to_msg(rep, module_id=mid))
        rclpy.spin_once(n, timeout_sec=0.02)
    end = time.time() + 10
    while len(got) < len(picked) and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    bad = [(mid, act, got.get(mid)) for _, mid, _, act in picked if got.get(mid) != act]
    print(f'{len(picked)} reports replayed through /line/defect_report; {len(got)} decisions back; '
          f'{len(picked) - len(bad)} agree with the offline rules')
    for b in bad[:5]:
        print('   MISMATCH', b)
    print('PASS' if not bad and len(got) == len(picked) else 'FAIL')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
