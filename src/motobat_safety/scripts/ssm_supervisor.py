#!/usr/bin/python3
"""Speed and separation monitoring at S3a, live on ROS: scanner fields -> robot speed scale. (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py stations:=s3a jobs:=true
    ros2 run motobat_safety ssm_supervisor.py --variant core|network [--shrink 1.0] [--no-warning]

A simulation of the safety logic, not a safety-rated implementation (on a real cell the scanner's
OSSDs go to the robot controller's safety unit, never through ROS). It stands in for both:

  scanner        /s3a/person (geometry_msgs/PointStamped, world, m) -> the field the person is in,
                 with 3.5's geometry (ssm_sim.geometry: the plan's swept footprint + Z_R, the
                 guarded opening) and fields (core: one safety-rated stop field at 2.24 m and a
                 NON-safety warning field at the slowdown distance; network: stop 1.49 m and a
                 safety-rated slowdown at 2.43 m). The decision is published 70 ms later
                 (microScan3 response, S).
  safety unit    the zone -> a target speed scale (stop 0, slowdown 0.065, clear 1), applied 50 ms
                 after the scanner's output (A), reached by a ramp of at most 1/T_S per second
                 (full speed to rest in T_S = 0.5 s, A: linear braking along the path).

The scale is published at 100 Hz as control_msgs/SpeedScalingFactor on
/s3a/inspector_arm_controller/speed_scaling_input: joint_trajectory_controller (ros2_controllers
4.43) runs its trajectory on a clock scaled by that factor, so the arm slows and stops ON its path
(UR's scaled JTC, upstreamed). Also /s3a/ssm/state (Float64MultiArray: zone seen by the scanner,
zone applied, target, factor) for the record.
"""
import argparse
import collections
import sys
from pathlib import Path

import rclpy
from control_msgs.msg import SpeedScalingFactor
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ssm  # noqa: E402
import ssm_sim as SS  # noqa: E402

REACH = SS.REPO / 'data/reach/p29_s1_fixed_band/reach.json'  # the plan S3a flies on the line (station_server.py)
RATE_HZ = 100.0


class Supervisor(Node):
    def __init__(self, variant, shrink, warning, cell='s3a'):
        super().__init__('ssm_supervisor', namespace=cell)
        self.des = ssm.Design()
        self.variant, self.shrink, self.warning = variant, shrink, warning
        self.rs, self.corridor = SS.geometry(str(REACH), self.des)
        self.person = None
        self.queue = collections.deque()             # (t_effective, zone): the scanner + safety-unit delays
        self.zone_seen, self.zone_applied, self.s = 0, 0, 1.0
        self.create_subscription(PointStamped, 'person', self.on_person, 10)
        # the controller subscribes TRANSIENT_LOCAL (system default, transient_local): a VOLATILE publisher
        # does not match it, and DDS drops every factor silently (29 Nov: the first live run did exactly that)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(SpeedScalingFactor, 'inspector_arm_controller/speed_scaling_input', qos)
        self.state = self.create_publisher(Float64MultiArray, 'ssm/state', 10)
        self.dt = 1.0 / RATE_HZ
        self.t_last = None
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f'{variant}: stop field {shrink * (self.des.distance(1.0) if variant == "core" else self.des.distance(SS.REDUCED)) / 1e3:.2f} m'
            f'{"" if variant == "network" or warning else " (warning field off)"}; T_R {self.des.t_r * 1e3:.0f} ms, '
            f'T_S {self.des.t_s_full:.2f} s; restricted space edge y {self.corridor[2]:.2f} m')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_person(self, m):
        self.person = (m.point.x, m.point.y)

    def tick(self):
        t = self.now()
        dt = self.dt if self.t_last is None else min(t - self.t_last, 0.1)
        self.t_last = t
        if self.person is not None:
            z = SS.zone_of(self.person, self.variant, self.corridor, self.des, self.shrink, self.warning)
            if z != self.zone_seen:
                self.zone_seen = z
                self.queue.append((t + self.des.t_r, z))          # 70 ms scanner + 50 ms safety unit
        while self.queue and self.queue[0][0] <= t:
            self.zone_applied = self.queue.popleft()[1]
        target = {2: 0.0, 1: SS.REDUCED, 0: 1.0}[self.zone_applied]
        step = dt / self.des.t_s_full
        self.s += max(-step, min(step, target - self.s))
        self.s = min(1.0, max(0.0, self.s))
        self.pub.publish(SpeedScalingFactor(factor=float(self.s)))
        self.state.publish(Float64MultiArray(data=[float(self.zone_seen), float(self.zone_applied), target, self.s]))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--variant', choices=['core', 'network'], default='core')
    ap.add_argument('--shrink', type=float, default=1.0)
    ap.add_argument('--no-warning', dest='warning', action='store_false')
    a, rest = ap.parse_known_args()
    rclpy.init(args=rest)
    n = Supervisor(a.variant, a.shrink, a.warning)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
