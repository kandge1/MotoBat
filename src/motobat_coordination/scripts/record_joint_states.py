#!/usr/bin/python3
"""Record every station's executed joint states while the line runs. (refine pass, 29 Nov)

    ros2 run motobat_coordination record_joint_states.py --out data/layout/executed.npz   (Ctrl-C or --seconds)

Subscribes /<st>/joint_states for the seven stations with an arm (line.launch.py) and keeps every sample whose
joints moved since the last kept one (more than 1e-4 rad), so long holds cost nothing. Saved per
station: times (s) and joint positions (rad, joint_1_s .. joint_6_t).
executed_envelopes.py (motobat_description) sweeps these through the line model: the envelopes of
what MoveIt and the controllers really did. Stop it with Ctrl-C or SIGTERM (it saves either way).
"""
import argparse
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

STATIONS = ('s1', 's3a', 's3b', 's3c', 's4a', 's4b', 's5')
J6 = ('1_s', '2_l', '3_u', '4_r', '5_b', '6_t')


class Recorder(Node):
    def __init__(self):
        super().__init__('joint_state_recorder')
        self.data = {st: ([], []) for st in STATIONS}
        self.last = {}
        for st in STATIONS:
            names = [f'{st}_joint_{j}' for j in J6]
            self.create_subscription(JointState, f'/{st}/joint_states',
                                     lambda m, st=st, names=names: self.on(st, names, m), 50)

    def on(self, st, names, m):
        d = dict(zip(m.name, m.position))
        if not all(n in d for n in names):
            return
        q = np.array([d[n] for n in names])
        prev = self.last.get(st)
        if prev is not None and np.abs(q - prev).max() < 1e-4:
            return
        self.last[st] = q
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.data[st][0].append(t)
        self.data[st][1].append(q)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', type=Path, default=Path('data/layout/executed.npz'))
    ap.add_argument('--seconds', type=float, default=0.0, help='stop after this long (0: until Ctrl-C)')
    a = ap.parse_args()
    # SIGINT / SIGTERM only set a flag, checked between spins: rclpy's own handlers shut the context
    # down mid-spin, and the next rclpy call then raised before anything was saved (29 Nov: two runs lost)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(1))
    n = Recorder()
    end = time.time() + a.seconds if a.seconds else float('inf')
    while not stop and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    out = {}
    for st, (ts, qs) in n.data.items():
        out[f'{st}_t'] = np.array(ts)
        out[f'{st}_q'] = np.array(qs).reshape(-1, 6)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(a.out, **out)
    print(', '.join(f'{st} {len(n.data[st][0])}' for st in STATIONS), f'samples -> {a.out}')
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
