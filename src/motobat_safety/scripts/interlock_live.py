#!/usr/bin/python3
"""The laser interlocks of S1b and S4b, tried on the running station. (1 Jan 2027)

    ros2 launch motobat_bringup line.launch.py stations:=s1b jobs:=true        (or s4b)
    ros2 run motobat_safety interlock_live.py s1b         (~65 s; or both at once: tools/station.py s1b --interlock)
    ros2 run motobat_safety interlock_live.py s4b         (~75 s)

laser_interlock.py proves the logic. This checks that the station's job really goes through it: it sends real jobs,
presses the e-stop, asks for a door and so on in the middle of a weld (/<st>/safety_event), and compares what
the station then does with what it must do. The beam and the moving parts are read from the markers the station draws
(/line/process, /line/tools), and S4b's arm from its joint states, not from the interlock's own state.

  s1b   in every message with a beam, the shutters must be down, the press closed and both side-plate heads forward.
        It also loads side plates from outside during a weld (/s1b/load_plates): the beam must not notice. And it
        runs the channels empty.
  s4b   while a beam is on, the shutters must be down, the press plate on the busbars and the arm standing still. The
        arm must stop on a trip, stay put until the reset, and never move while the lamp over the door is red
        (unlocked).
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
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String
from visualization_msgs.msg import Marker, MarkerArray

from motobat_interfaces.action import StationJob

SHUT_Z, SHOE_X, HEAD_Y = 0.965, 0.1775, 0.0755      # m: where shutters, press shoes and heads are when the cell is closed
PLATE_DOWN = 0.900                                  # m: S4b's press plate on the busbars (its origin is the pallet top)
TOL = 1e-3
STOP_S = 0.06                                       # s: the arm must stand this long after a trip. A move between two welds lasts
#                                                     ~0.2 s, so an arm that only finishes its move is too late (98-112 ms measured; with the stop: 17-23 ms)
MOVES = 1e-4                                        # rad between two joint states (10 ms): the arm moves


class Live(Node):
    def __init__(self, st):
        super().__init__('interlock_live')
        self.st = st
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, f'/{st}/safety_event', 10)
        self.plates = self.create_publisher(Int32, '/s1b/load_plates', 10)
        self.job = ActionClient(self, StationJob, f'/{st}/station_job')
        self.parts, self.on, self.beams, self.open_beams, self.off_t = {}, False, 0, [], None
        self.on_t = 0.0
        self.queue, self.offs = {}, 0                       # length of the plates drawn in each channel (m); times the beam went off
        self.lit = threading.Event()
        self.create_subscription(MarkerArray, '/line/tools', self.on_tools, latched)
        self.create_subscription(MarkerArray, '/line/process', self.on_process, 50)
        self.q, self.t_arm, self.red, self.moved_red = None, 0.0, False, 0         # S4b's arm: joints, when it last moved; the door's lamp
        if st == 's4b':
            self.create_subscription(JointState, '/s4b/joint_states', self.on_arm, 50)

    def on_arm(self, m):
        q = list(m.position)
        if self.q and max(abs(a - b) for a, b in zip(q, self.q)) > MOVES:
            self.t_arm = time.monotonic()
            self.moved_red += self.red
            if self.on and self.t_arm - self.on_t > 0.02:                 # (the two topics may arrive 20 ms apart)
                self.open_beams.append(['the arm moves'])
        self.q = q

    def on_tools(self, a):
        mine = [m for m in a.markers if m.ns == f'{self.st}_tools']
        self.parts.update({m.id: m.pose.position for m in mine})
        self.queue.update({m.id: m.scale.y if m.action == Marker.ADD else 0.0 for m in mine if m.id in (10, 11)})
        for m in mine:
            if self.st == 's4b' and m.id == 3:
                self.red = m.color.r > 0.5

    def not_closed(self):
        p = self.parts
        bad = [] if p else ['no drawing of the station']
        if self.st == 's4b':
            bad += [f'{w} {abs(p[i].z - z) * 1e3:.0f} mm off' for i, w, z in ((0, 'press plate', PLATE_DOWN), (1, 'shutter', SHUT_Z), (2, 'shutter', SHUT_Z))
                    if i not in p or abs(p[i].z - z) > TOL]
            return bad + (['the arm moved just before'] if time.monotonic() - self.t_arm < 0.02 else [])
        for i, what, at, want in ((0, 'press arm', lambda q: abs(q.x), SHOE_X), (1, 'press arm', lambda q: abs(q.x), SHOE_X),
                                  (0, 'press arm', lambda q: q.y, 0.0), (1, 'press arm', lambda q: q.y, 0.0),
                                  (2, 'side head', lambda q: abs(q.y), HEAD_Y), (3, 'side head', lambda q: abs(q.y), HEAD_Y),
                                  (8, 'shutter', lambda q: q.z, SHUT_Z), (9, 'shutter', lambda q: q.z, SHUT_Z)):
            if i in p and abs(at(p[i]) - want) > TOL:
                bad.append(f'{what} {abs(at(p[i]) - want) * 1e3:.0f} mm off')
        return bad

    def on_process(self, a):
        ms = [m for m in a.markers if m.ns == f'{self.st}_beam']
        if any(m.action == Marker.ADD for m in ms):
            self.on_t = self.on_t if self.on else time.monotonic()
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

    def run(self, module, during=None, wait_s=0.25):
        """One job; `during`: an event to send, or a function to call, wait_s after the beam comes on. Returns (result, beam messages, s from the event to beam off)."""
        self.lit.clear()
        n, sent = self.beams, None
        gh = wait(self.job.send_goal_async(StationJob.Goal(module_id=module, stage='pre_busbar' if self.st == 's1b' else 'pre_weld')))
        rf = gh.get_result_async()
        if during:
            if not self.lit.wait(10.0):
                return wait(rf).result, 0, math.nan
            time.sleep(wait_s)
            sent = time.monotonic()
            during() if callable(during) else self.event(during)
        r = wait(rf).result
        time.sleep(0.2)
        return r, self.beams - n, (self.off_t - sent) if sent and self.off_t else math.nan


def wait(future, timeout=90.0):
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > end:
            raise TimeoutError('the station did not answer')
        time.sleep(0.005)
    return future.result()


def main():
    st = sys.argv[1] if len(sys.argv) > 1 else 's1b'
    if st not in ('s1b', 's4b'):
        sys.exit('stations: s1b, s4b')
    rclpy.init()
    n = Live(st)
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    if not n.job.wait_for_server(timeout_sec=30) or not wait_for(lambda: n.pub.get_subscription_count() and n.parts and (n.plates.get_subscription_count() if st == 's1b' else n.q)):
        sys.exit(f'{st} is not running: ros2 launch motobat_bringup line.launch.py stations:={st} jobs:=true')
    results = []

    def expect(what, module, ok, beam, words='', before=(), during=None, also=lambda: True, wait_s=0.25):
        for e in before:
            e() if callable(e) else n.event(e)
            time.sleep(0.15)
        r, beams, delay = n.run(module, during, wait_s)
        good = r.ok == ok and bool(beams) == beam and words in r.message and also()
        if during and not ok and wait_s < 1:
            good &= delay < 0.1
        results.append(good)
        print(f'{"ok  " if good else "FAIL"} {what}\n       -> {"job done" if r.ok else "job failed"}, {"beam seen" if beams else "no beam"}'
              f'{f", off {delay * 1e3:.0f} ms after the event" if during and not ok and wait_s < 1 else ""}; {r.message}', flush=True)

    (press_and_plates if st == 's1b' else gp25)(n, expect)
    bad = n.open_beams
    results.append(not bad and n.beams > 0)
    print(f'{"ok  " if results[-1] else "FAIL"} {n.beams} messages with a beam: shutters down, '
          f'{"press closed and heads forward" if st == "s1b" else "press plate down and the arm standing"} in {"all" if not bad else f"all but {len(bad)}, e.g. {bad[0]}"}')
    if st == 's4b':
        results.append(not n.moved_red)
        print(f'{"ok  " if results[-1] else "FAIL"} the arm {"never moved" if not n.moved_red else "MOVED"} with the door unlocked')
    print(f'{"PASS" if all(results) else "FAIL"}: {sum(results)} of {len(results)}', flush=True)
    ex.shutdown(timeout_sec=1.0)
    rclpy.try_shutdown()
    return 0 if all(results) else 1


def press_and_plates(n, expect):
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


def gp25(n, expect):
    """S4b. Each full module takes ~40 s with planning, so most jobs here are cut short and only one is finished."""
    mark = {}

    def remember():
        mark['t'] = time.monotonic()

    def still():                                                  # no move since remember()
        time.sleep(0.3)
        return n.t_arm < mark['t']

    def stopped_by(name):                                         # the event, sent while the arm is on its way to the next weld
        def act():
            if not wait_for(lambda: not n.on, 3) or not wait_for(lambda: time.monotonic() - n.t_arm < 0.02, 5):
                return
            mark['sent'] = time.monotonic()
            n.event(name)
        return act

    def in_time():                                                # it was on its way, and stood soon after the event
        time.sleep(0.5)
        took = n.t_arm - mark.pop('sent', -math.inf)
        print(f'     the arm moved on for {max(took, 0) * 1e3:.0f} ms after the event')
        return took < STOP_S

    def after_the_module():                                       # the lock let go only once the job was over and the arm stood
        return wait_for(lambda: n.red, 1.0) and not n.moved_red

    remember()
    expect('e-stop during a weld', 'b', False, True, 'of 24 welds', during='estop_press', wait_s=0.1)
    remember()
    expect('the e-stop is released, nobody presses reset: no beam, and the arm stays', 'b', False, False, 'reset not pressed', before=['estop_release'], also=still)
    expect('another module while b is under the press plate', 'c', False, False, 'b is still under the press plate', before=['reset'], also=still)
    expect(f'the guard is breached while the arm moves: it stops within {STOP_S * 1e3:.0f} ms', 'b', False, True, 'guard breached',
           during=stopped_by('guard_breach'), wait_s=1.0, also=in_time)
    expect('b is finished; a door asked for in its next weld opens only after the last', 'b', True, True, 'resumed', before=['guard_repaired', 'reset'],
           during='door_unlock_request', wait_s=0.1, also=after_the_module)
    remember()
    expect('the next module with that door unlocked', 'c', False, False, 'door unlocked', also=still)
    expect('the door is locked again, and reset: the laser comes on (then the e-stop ends the test)', 'c', False, True, 'e-stop pressed',
           before=['door_close_and_lock', 'reset'], during='estop_press', wait_s=0.1)
    n.event('estop_release')
    n.event('reset')


def wait_for(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.05)
    return bool(cond())


if __name__ == '__main__':
    raise SystemExit(main())
