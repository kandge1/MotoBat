#!/usr/bin/python3
"""The line's reject/rework decision as a ROS node. (task 3.4 refine)

    subscribes  /line/defect_report  (motobat_interfaces/DefectReport from S3a/S3b/S3c)
    publishes   /line/decision       (motobat_interfaces/LineDecision: PASS, REWORK, REJECT, HOLD)

The rules are line_rules.decide, the same code decision_check.py scores on the 1.7 dataset. The
report message is turned back into the dict the rules read (findings' classes, adjacent terminal
height differences, busbar gaps).
"""
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node

from motobat_interfaces.msg import DefectReport, LineDecision

sys.path.insert(0, str(Path(__file__).resolve().parent))
import line_rules as R  # noqa: E402

RESULT = {DefectReport.OK: 'OK', DefectReport.NOK: 'NOK', DefectReport.INCOMPLETE: 'INCOMPLETE'}


def to_dict(msg: DefectReport) -> dict:
    meas = {'adjacent_dh': [], 'gaps': {}}
    for m in msg.measurements:
        v = {kv.key: kv.value for kv in m.values}
        if m.kind == 'adjacent_dh' and 'dh' in v:
            meas['adjacent_dh'].append({'pins': [int(v.get('pins[0]', -1)), int(v.get('pins[1]', -1))], 'dh': v['dh']})
        elif m.kind == 'gaps' and 'gap' in v:
            meas['gaps'][m.id] = {'gap': v['gap']}
    return {'result': RESULT[msg.result], 'findings': [{'cls': f.cls} for f in msg.findings], 'measurements': meas}


class LineDecisionNode(Node):
    def __init__(self):
        super().__init__('line_decision')
        self.pub = self.create_publisher(LineDecision, '/line/decision', 10)
        self.create_subscription(DefectReport, '/line/defect_report', self.on_report, 10)

    def on_report(self, msg):
        action, reasons = R.decide(to_dict(msg), msg.stage)
        out = LineDecision(module_id=msg.module_id, stage=msg.stage, action=action, reasons=reasons)
        out.header = msg.header
        self.pub.publish(out)
        self.get_logger().info(f'{msg.module_id} {msg.stage}: {action} {reasons[:1]}')


def main():
    rclpy.init()
    n = LineDecisionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
