#!/usr/bin/python3
"""S1b's laser interlock, tried on the running station. (1 Jan 2027)

    ros2 launch motobat_bringup line.launch.py stations:=s1b jobs:=true
    ros2 run motobat_safety interlock_live.py            (~65 s; or both at once: tools/station.py s1b --interlock)

laser_interlock.py proves the logic. This checks that the station's job really goes through it: it sends S1b real jobs,
presses the e-stop, asks for a door and drops the press in the middle of a weld (/s1b/safety_event), and
compares what the station then does with what it must do. The beam and the moving parts are read from the markers the station draws
(/line/process, /line/tools), not from the interlock's own state. In every message with a beam, the shutters must be
down, the press closed and both side-plate heads forward. It also loads side plates from outside during a weld
(/s1b/load_plates): the beam must not notice. And it runs the channels empty.
"""
import math
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32, String
from visualization_msgs.msg import Marker, MarkerArray

from motobat_interfaces.action import StationJob

SHUT_Z, SHOE_X, HEAD_Y = 0.965, 0.1775, 0.0755      # m: where shutters, press shoes and heads are when the cell is closed
TOL = 1e-3


class Live(Node):
    def __init__(self):
        super().__init__('interlock_live')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/s1b/safety_event', 10)
        self.plates = self.create_publisher(Int32, '/s1b/load_plates', 10)
        self.job = ActionClient(self, StationJob, '/s1b/station_job')
        self.parts, self.on, self.beams, self.open_beams, self.off_t = {}, False, 0, [], None
        self.queue, self.offs = {}, 0                       # length of the plates drawn in each channel (m); times the beam went off
        self.lit = threading.Event()
        self.create_subscription(MarkerArray, '/line/tools', self.on_tools, latched)
        self.create_subscription(MarkerArray, '/line/process', self.on_process, 50)

    def on_tools(self, a):
        mine = [m for m in a.markers if m.ns == 's1b_tools']
        self.parts.update({m.id: m.pose.position for m in mine})
        self.queue.update({m.id: m.scale.y if m.action == Marker.ADD else 0.0 for m in mine if m.id in (10, 11)})

    def not_closed(self):
        p = self.parts
        bad = [] if p else ['no drawing of the station']
        for i, what, at, want in ((0, 'press arm', lambda q: abs(q.x), SHOE_X), (1, 'press arm', lambda q: abs(q.x), SHOE_X),
                                  (0, 'press arm', lambda q: q.y, 0.0), (1, 'press arm', lambda q: q.y, 0.0),
                                  (2, 'side head', lambda q: abs(q.y), HEAD_Y), (3, 'side head', lambda q: abs(q.y), HEAD_Y),
                                  (8, 'shutter', lambda q: q.z, SHUT_Z), (9, 'shutter', lambda q: q.z, SHUT_Z)):
            if i in p and abs(at(p[i]) - want) > TOL:
                bad.append(f'{what} {abs(at(p[i]) - want) * 1e3:.0f} mm off')
        return bad

    def on_process(self, a):
        ms = [m for m in a.markers if m.ns == 's1b_beam']
        if any(m.action == Marker.ADD for m in ms):
            self.on, self.beams = True, self.beams + 1
            bad = self.not_closed()
            if bad:
                self.open_beams.append(bad)
            self.lit.set()
        elif ms and self.on:
            self.on, self.off_t, self.offs = False, time.monotonic(), self.offs + 1

    def event(self, name):
        self.pub.publish(String(data=name))

    def load(self, n):
        self.plates.publish(Int32(data=n))

    def run(self, module, during=None):
        """One job; `during`: an event to send, or a function to call, once the beam is on. Returns (result, beam messages, s from the event to beam off)."""
        self.lit.clear()
        n, sent = self.beams, None
        gh = wait(self.job.send_goal_async(StationJob.Goal(module_id=module, stage='pre_busbar')))
        rf = gh.get_result_async()
        if during:
            if not self.lit.wait(10.0):
                return wait(rf).result, 0, math.nan
            time.sleep(0.25)
            sent = time.monotonic()
            during() if callable(during) else self.event(during)
        r = wait(rf).result
        time.sleep(0.2)
        return r, self.beams - n, (self.off_t - sent) if sent and self.off_t else math.nan


def wait(future, timeout=30.0):
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > end:
            raise TimeoutError('S1b did not answer')
        time.sleep(0.005)
    return future.result()


def main():
    rclpy.init()
    n = Live()
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    if not n.job.wait_for_server(timeout_sec=30) or not wait_for(lambda: n.pub.get_subscription_count() and n.plates.get_subscription_count() and n.parts):
        sys.exit('S1b is not running: ros2 launch motobat_bringup line.launch.py stations:=s1b jobs:=true')
    results = []

    def expect(what, module, ok, beam, words='', before=(), during=None, also=lambda: True):
        for e in before:
            e() if callable(e) else n.event(e)
            time.sleep(0.15)
        r, beams, delay = n.run(module, during)
        good = r.ok == ok and bool(beams) == beam and words in r.message and also()
        if during and not ok:
            good &= delay < 0.1
        results.append(good)
        print(f'{"ok  " if good else "FAIL"} {what}\n       -> {"job done" if r.ok else "job failed"}, {"beam seen" if beams else "no beam"}'
              f'{f", off {delay * 1e3:.0f} ms after the event" if during and not ok else ""}; {r.message}', flush=True)

    expect('a normal module', 'a', True, True)
    expect('e-stop during the weld', 'b', False, True, 'The press still holds', during='estop_press')
    expect('the e-stop is released, nobody presses reset', 'b', False, False, 'reset not pressed', before=['estop_release'])
    expect('another module while b is in the press', 'c', False, False, 'b is still in the press', before=['reset'])
    expect('the same module after the reset', 'b', True, True, 'resumed')
    expect('a door is asked for during the weld: it stays locked until the laser is off', 'd', True, True, during='door_unlock_request')
    expect('the next module with that door unlocked', 'e', False, False, 'door unlocked')
    expect('the door is locked again, and reset', 'e', True, True, before=['door_close_and_lock', 'reset'])
    expect('the press loses its pressure during the weld', 'f', False, True, 'scrap', during='press_fails')
    expect('the module after that', 'g', True, True)
    time.sleep(1.5)                                           # the next plates are in the heads by then
    n.load(-100)
    time.sleep(0.3)
    was, offs = dict(n.queue), n.offs
    grown = lambda: all(abs(n.queue[i] - was[i] - 50 * 0.0015) < 0.0016 for i in (10, 11)) and n.offs == offs + 1    # +50, and the next job's one out
    expect('a person loads 50 side plates a side from outside during the weld: the beam stays on to the end', 'h', True, True,
           during=lambda: n.load(50), also=grown)
    time.sleep(1.5)
    expect('the channels are empty: the two plates in the heads still make one module', 'i', True, True, before=[lambda: n.load(-200)])
    expect('the module after that', 'j', False, False, 'no side plates left')
    expect('plates are loaded at the shelves', 'j', True, True, before=[lambda: n.load(100)])
    bad = n.open_beams
    results.append(not bad and n.beams > 0)
    print(f'{"ok  " if results[-1] else "FAIL"} {n.beams} messages with a beam: shutters down, press closed and heads forward in '
          f'{"all" if not bad else f"all but {len(bad)}, e.g. {bad[0]}"}')
    print(f'{"PASS" if all(results) else "FAIL"}: {sum(results)} of {len(results)}', flush=True)
    ex.shutdown(timeout_sec=1.0)
    rclpy.try_shutdown()
    return 0 if all(results) else 1


def wait_for(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.05)
    return bool(cond())


if __name__ == '__main__':
    raise SystemExit(main())
