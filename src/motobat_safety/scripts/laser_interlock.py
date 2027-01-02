#!/usr/bin/python3
"""The laser cells S4b and S1b: the laser-enable interlock, and an exhaustive check of it. (task 3.5b)

    laser_interlock.py [s4b] [s1b]      check a cell (default both): all reachable states, every single stuck channel

Both cells are Class 4 laser cells. S4b: the GP25's MOTOPAC-RL2D with an 8 kW, 1050-1090 nm fibre laser
(project_plan.md §4A.7). S1b (1 Jan 2027): four fixed heads that weld the side plates on while the press holds the
stack. So each process zone is enclosed (ISO 11553-1:2020, laser processing machines; IEC 60825-4:2022, laser
guards: both cited by number and title only, their texts were not read). A cell (line_fixtures.xacro s4b_*, s1b_*)
has four walls and a roof, two pallet openings each closed by a laser-rated roller shutter, and maintenance doors
with guard locking: one at S4b; two at S1b, because the belt splits its cell in two. They are opened for maintenance
only: S1b's side plates are loaded from outside, through a closed channel in each side wall. The channels are open
to the person loading all the time, and keep the light in by their shape alone (analysis/s1b_check.py). Nothing
in them has to be sensed, so they are no input here. The HC10DT cells next door are outside (task 3.5).

Laser enable (to the laser source's safety interlock and safety shutter) requires, together:
    every door closed AND locked, both shutters closed, pallet clamped, e-stop circuit healthy, active guard (wall
    breach sensor) healthy, no latched fault, nothing tripped, the cell controller's request, and that the beam
    has something to land on:
      S4b  the robot stands still in its weld zone (the GP25 safety unit's safe zone/standstill output)
      S1b  the press is closed on the stack, and both side plates are held against it. Without them the four
           beams pass through the empty press and land on the cell's walls and plate channels (stray_beams)
Guard locking: a door unlocks only on request, and only after the laser has been off for T_OFF and S4b's robot
stands still (power-to-unlock); a shutter, and S1b's press, open only on request with the laser off for T_OFF. Whatever
trips the laser never opens the press: half-welded side plates could not hold the 3 kN stack.

S4b's robot (1 Jan 2027): the GP25 is no cobot, so the same logic gives it its permission to move: nothing tripped
since the last reset. Until then the lock waited for the laser only. But between two welds the laser is off and
the arm is on its way, so a door asked for in mid-job came unlocked beside a moving robot.

No restart by itself (1 Jan 2027; S4b lacked it until then: releasing the e-stop switched its laser back on).
Power-up, an e-stop, an opened or unlocked door, a breached guard or a latched fault trip the cell. It stays off
until all of them are healthy, somebody has pressed reset, and the controller has dropped its request and made a new
one. IEC 60204-1:2016 9.2.3.4, as quoted in ABB's AC500-S safety manual (help.plc.abb.com/sf_emergencystop.html, read
1 Jan 2027; the standard itself was not read): "The reset of the command shall not restart the machinery but only
permit restarting."

Inputs are read on two channels (ISO 13849-1 Category 3: one fault must not lose the safety function,
and should be detected): a signal counts as safe only if BOTH channels say so; channels that disagree
for longer than T_DISC latch a fault, cleared only by a reset when both agree again. The robot's safe
zone/standstill signals are already safety-rated outputs (their own dual channels inside the FSU). S1b's press and
side-plate heads have no such unit: they are read by ordinary pairs of switches, so their stuck channels are
checked too.

The check: breadth-first search over every event sequence (doors, lock requests, shutters, pallet, clamp, robot or
press, e-stop, guard, request, reset), with a safety-PLC scan after every event, for the fault-free system and
for every single sensor channel stuck at 0 or at 1. Invariant, on the TRUE physical state:
    laser on  =>  doors shut and locked, shutters shut, pallet clamped, beam on the work, e-stop healthy, guard
                  intact, and since the last trip a reset and then a new request
    S4b: robot allowed to move  =>  door shut and locked, e-stop healthy, guard intact, reset since the last trip
         door unlocked          =>  robot standing still
Controls: the same search on a SINGLE-channel design, on one without the restart lock-out, and at S4b on one whose
lock doesn't wait for the robot, must find a violation (else the check could not fail). And from every fault-free state the laser can come on again (an
interlock that never lets the laser on would pass everything above).

Not covered: the press itself as a hazard to people (3 kN), which needs its own safety function.
"""
from __future__ import annotations

import itertools
import math
import os
import re
import sys
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import NamedTuple

T_DISC = 3          # scans a discrepancy may last before it latches a fault (A: switch bounce, ~30 ms)
T_OFF = 2           # scans the laser must have been off before a door, shutter or the press may open (A)
SCAN_MS = 10        # ms per safety-PLC scan (A)


@dataclass(frozen=True)
class Cell:
    name: str
    title: str
    inputs: tuple           # read on two channels; True = the safe value (door closed, lock engaged, clamped, ...)
    rated: tuple = ()       # one output of a unit that is safety-rated itself

    @property
    def trips(self):        # of the inputs: those that stop the laser until a reset
        return tuple(n for n in self.inputs if n in ('door', 'lock', 'door2', 'lock2', 'estop', 'guard'))


S4B = Cell('s4b', 'S4b, GP25 busbar welds', ('door', 'lock', 'sh_in', 'sh_out', 'clamp', 'estop', 'guard'), ('robot_hold',))
S1B = Cell('s1b', 'S1b, press and side-plate welds',
           ('door', 'lock', 'door2', 'lock2', 'sh_in', 'sh_out', 'clamp', 'estop', 'guard', 'press', 'plates'))
CELLS = {c.name: c for c in (S4B, S1B)}
UNSAFE = dict(door='door open', lock='door unlocked', door2='second door open', lock2='second door unlocked',
              sh_in='shutter in open', sh_out='shutter out open', clamp='pallet not clamped',
              robot_hold='robot not at its weld pose', press='press not closed on the stack',
              plates='side plates not in place', estop='e-stop pressed', guard='guard breached')


class State(NamedTuple):
    # physical truth
    door: bool = True
    lock: bool = True
    door2: bool = True
    lock2: bool = True
    sh_in: bool = True
    sh_out: bool = True
    clamp: bool = False
    robot_hold: bool = False                # standing still at a weld pose
    still: bool = True                      # standing still anywhere (S1b has no robot: always True)
    press: bool = False
    plates: bool = False
    estop: bool = True
    guard: bool = True
    request: bool = False
    # controller memory
    laser: bool = False
    motion: bool = False                    # the robot's permission to move
    off_scans: int = T_OFF
    disc: tuple = ()
    fault: bool = False
    trip: int = 2                           # 2 tripped (power-up counts), 1 reset but the request not dropped yet, 0 clear
    unlock_req: tuple = (False, False)      # door, door2
    open_req: tuple = (False, False)        # shutter in, out
    press_req: bool = False
    # the check's own record, kept from the truth and never read by the logic; same meaning as trip
    history: int = 2


def power_up(cell):
    return State(disc=(0,) * len(cell.inputs))


def scan(s: State, fault=None, dual=True, cell=S4B, lockout=True, wait_still=True) -> State:
    """One safety-PLC scan: read inputs, monitor discrepancies, decide outputs, actuate locks/shutters/press.
    fault: (input, channel, value) of a stuck channel. dual, lockout, wait_still: off only for the controls."""
    ok, tripped, latch, disc = True, False, s.fault, list(s.disc)
    for i, n in enumerate(cell.inputs):
        a = b = getattr(s, n)
        if fault is not None and fault[0] == n:
            a, b = (fault[2], b) if fault[1] == 0 else (a, fault[2])
        if dual:
            good = a and b
            disc[i] = min(disc[i] + 1, T_DISC + 1) if a != b else 0   # saturate: only > T_DISC matters
            latch = latch or disc[i] > T_DISC
        else:
            good = a
        if not good:
            ok = False
            tripped = tripped or n in cell.trips
    ok = ok and all(getattr(s, n) for n in cell.rated)
    trip = 2 if tripped or latch else 0 if s.trip == 1 and not s.request else s.trip
    laser = ok and s.request and not latch and (trip == 0 or not lockout)
    off = 0 if laser else min(s.off_scans + 1, T_OFF)               # saturate: only >= T_OFF matters
    free = not laser and off >= T_OFF                               # guard locking: release only now, and only on request
    enter = free and (s.still or not wait_still)
    opens = enter and any(s.unlock_req)                             # the robot's permission goes in the scan that opens the lock
    return s._replace(laser=laser, motion=bool(cell.rated) and trip < 2 and not opens, off_scans=off, disc=tuple(disc), fault=latch, trip=trip,
                      lock=s.lock and not (s.unlock_req[0] and enter), lock2=s.lock2 and not (s.unlock_req[1] and enter),
                      sh_in=s.sh_in and not (s.open_req[0] and free), sh_out=s.sh_out and not (s.open_req[1] and free),
                      press=s.press and not (s.press_req and free))


def events(s: State, cell=S4B):
    """Everything that can happen between two scans (people, process, the cell controller)."""
    yield 'request_on', s._replace(request=True)
    yield 'request_off', s._replace(request=False)
    for i, d in enumerate(('door', 'door2')):
        if d not in cell.inputs:
            continue
        lock, req = ('lock', 'lock2')[i], lambda v, i=i: tuple(v if k == i else r for k, r in enumerate(s.unlock_req))
        yield f'{d}_unlock_request', s._replace(unlock_req=req(True))
        if not getattr(s, lock):
            yield f'{d}_open', s._replace(**{d: False})
        yield f'{d}_close_and_lock', s._replace(**{d: True, lock: True}, unlock_req=req(False))
    yield 'shutter_in_open_req', s._replace(open_req=(True, s.open_req[1]))
    yield 'shutter_out_open_req', s._replace(open_req=(s.open_req[0], True))
    yield 'shutters_close', s._replace(sh_in=True, sh_out=True, open_req=(False, False))
    if not (s.sh_in and s.sh_out):                  # the pallet can only move through an open shutter
        yield 'unclamp', s._replace(clamp=False)
    yield 'clamp', s._replace(clamp=True)
    if 'robot_hold' in cell.rated:
        if s.motion:                                                # its safety unit lets it start only then
            yield 'robot_moves', s._replace(robot_hold=False, still=False)
        if not s.still:                                             # stopping takes time, also after a trip
            yield 'robot_holds', s._replace(robot_hold=True, still=True)
            yield 'robot_parks', s._replace(robot_hold=False, still=True)
    if 'press' in cell.inputs:
        yield 'press_closes', s._replace(press=True, press_req=False)
        yield 'press_open_request', s._replace(press_req=True)
        yield 'press_fails', s._replace(press=False)                # pressure lost: it opens unasked
        yield 'plates_on', s._replace(plates=True)
        yield 'plates_off', s._replace(plates=False)                # drawn back, or a plate dropped
    yield 'estop_press', s._replace(estop=False)
    yield 'estop_release', s._replace(estop=True)
    yield 'guard_breach', s._replace(guard=False)
    yield 'guard_repaired', s._replace(guard=True)
    yield 'reset', s._replace(fault=False, disc=(0,) * len(cell.inputs), trip=min(s.trip, 1))


def remember(s: State, event, cell):
    """The check's own record of trips, from the truth: 2 until everything is healthy and reset is pressed, then 1
    until the request is dropped, then 0."""
    h = s.history
    if not all(getattr(s, n) for n in cell.trips):
        h = 2
    else:
        h = 1 if h == 2 and event == 'reset' else h
        h = 0 if h == 1 and not s.request else h
    return s if h == s.history else s._replace(history=h)


def violation(s: State, cell=S4B):
    """The invariant, on the physical truth."""
    bad = []
    if s.laser:
        bad = ['laser on with ' + UNSAFE[n] for n in cell.inputs + cell.rated if not getattr(s, n)]
        if s.history:
            bad.append('laser on with no reset and new request since the last trip')
    if s.motion:
        bad += ['robot may move with ' + UNSAFE[n] for n in cell.trips if not getattr(s, n)]
        if s.history == 2:
            bad.append('robot may move with no reset since the last trip')
    if not s.still and not s.lock:
        bad.append('door unlocked while the robot moves')
    return bad or None


class Found(NamedTuple):
    states: int
    bad: tuple | None           # (events, what is wrong) of the first violation
    caught: bool                # the stuck channel latches the fault in some reachable state
    stuck: int                  # dead_ends=True: states from which the laser can never come on again


def explore(fault=None, dual=True, cell=S4B, lockout=True, wait_still=True, dead_ends=False, limit=3_000_000) -> Found:
    """All states reachable from power-up; stops at the first violation. lockout=False (the control) starts from a
    cell that is already running, so that only a restart after a trip can fail it, not the missing first reset."""
    start = scan(power_up(cell) if lockout else power_up(cell)._replace(trip=0, history=0), fault, dual, cell, lockout, wait_still)
    seen, q, caught, before = {start: None}, deque([start]), False, {}
    while q:
        s = q.popleft()
        caught = caught or s.fault
        v = violation(s, cell)
        if v:
            path, x = [], s
            while seen[x] is not None:
                x, ev = seen[x]
                path.append(ev)
            return Found(len(seen), (list(reversed(path)), v), caught, 0)
        for name, s2 in events(s, cell):
            s3 = scan(remember(s2, name, cell), fault, dual, cell, lockout, wait_still)
            if dead_ends:
                before.setdefault(s3, []).append(s)
            if s3 not in seen:
                seen[s3] = (s, name)
                q.append(s3)
                if len(seen) > limit:
                    raise RuntimeError('state space larger than expected')
    stuck = 0
    if dead_ends:                                   # backwards from every state with the laser on
        q = deque(s for s in seen if s.laser)
        alive = set(q)
        while q:
            for p in before.get(q.popleft(), ()):
                if p not in alive:
                    alive.add(p)
                    q.append(p)
        stuck = len(seen) - len(alive)
    return Found(len(seen), None, caught, stuck)


def faults(cell=S4B):
    return list(itertools.product(cell.inputs, (0, 1), (False, True)))


def _one(job):
    return explore(**job)


def check(cell, workers=min(12, os.cpu_count() or 1)):
    """Every search for one cell, on `workers` processes: {'free', 'faults': {fault: Found}, 'single', 'no_lockout'}, and
    for a cell with a robot 'no_still'."""
    fs, ch0 = faults(cell), [f for f in faults(cell) if f[1] == 0]
    jobs = ([dict(cell=cell, dead_ends=True), dict(cell=cell, lockout=False)] + [dict(fault=f, cell=cell) for f in fs]
            + [dict(fault=f, cell=cell, dual=False) for f in ch0] + ([dict(cell=cell, wait_still=False)] if cell.rated else []))
    with ProcessPoolExecutor(workers) as ex:
        r = list(ex.map(_one, jobs))
    out = dict(free=r[0], no_lockout=r[1], faults=dict(zip(fs, r[2:])), single=dict(zip(ch0, r[2 + len(fs):])))
    return out | (dict(no_still=r[-1]) if cell.rated else {})


def passed(r):
    return (r['free'].bad is None and r['free'].stuck == 0 and all(f.bad is None and f.caught for f in r['faults'].values())
            and r['no_lockout'].bad is not None and any(f.bad for f in r['single'].values())
            and ('no_still' not in r or r['no_still'].bad is not None))


class Interlock:
    """The checked logic, for a station's job to run its laser through (station_server.py s1b, s4b). Only the events above
    exist, so the job can't reach a state that the check has not seen."""

    def __init__(self, cell):
        self.cell = cell
        self.s = scan(power_up(cell), cell=cell)

    def do(self, *names):
        """Events in order, a scan after each. False at the first one that can't happen now (or doesn't exist)."""
        for name in names:
            s2 = dict(events(self.s, self.cell)).get(name)
            if s2 is None:
                return False
            self.s = scan(s2, cell=self.cell)
        return True

    def wait(self, scans=T_OFF):
        for _ in range(scans):
            self.s = scan(self.s, cell=self.cell)

    @property
    def laser(self):
        return self.s.laser

    @property
    def motion(self):
        return self.s.motion

    def blocked_by(self, names=None):
        """Why the laser can't come on, in words: of `names` (default every input), and a trip that waits for its reset."""
        why = [UNSAFE[n] for n in names or self.cell.inputs + self.cell.rated if not getattr(self.s, n)]
        return why + (['reset not pressed'] if self.s.trip == 2 else [])


# S4b's cycle, s (A unless marked): laser-rated roller shutter 1.0 s per stroke, pallet
# lift-and-clamp 0.5 s each way, weld 11.2 s (welder_check.py: 5.17 s of motion + 24 x 0.25 s of scanning), and at each of the
# 24 welds STILL_S until the robot's safety unit has seen it stand still,
# laser off before a shutter or the door may open: T_OFF scans. S1b's shutters run while its press closes and
# opens, and add no time (station_server.py S1B_S).
SHUTTER_S, STILL_S = 1.0, 0.05
TIMING = dict(shutter_in_close=SHUTTER_S, clamp=0.5, weld=11.2, standstill=24 * STILL_S, laser_off=T_OFF * SCAN_MS / 1e3, unclamp=0.5,
              shutter_out_open=SHUTTER_S)


def stray_beams():
    """S1b's four beams with nothing in the press: [(where, x, y mm)] on the walls' inner faces, or on the steel side of
    the plate channel in front of them, x and y from the stop. Seams and tilt: tools/line_cad.py. In plan view: a
    beam leaves its head through the seam and runs on, outwards."""
    text = (Path(__file__).resolve().parents[2] / 'motobat_description/urdf/line_layout.xacro').read_text()
    v = lambda n: 1e3 * float(re.search(rf'name="{n}"\s+value="([-\d.]+)"', text).group(1))  # noqa: E731
    seam_x, seam_y, tilt, half = 172.4, 75.5, math.tan(math.radians(20.0)), 25.0
    out = []
    for sx, sy in itertools.product((-1, 1), (-1, 1)):
        end = abs(v('s1b_wall_down_x' if sx > 0 else 's1b_wall_up_x') - v('s1b_datum_x')) - half
        side = v('s1b_wall_y') - half
        channel = -v('s1b_channel_x1') if sx < 0 else math.inf         # its side faces the press; it runs from the belt out through the wall
        dy = min((end - seam_x) / tilt, side + seam_y)                # first wall reached: end wall or far side wall
        if seam_x + dy * tilt > channel:
            dy = (channel - seam_x) / tilt
            out.append(('plate channel', -channel, sy * (seam_y - dy)))
            continue
        y = seam_y - dy
        out.append(('side wall' if -y >= side - 1e-6 else 'pallet opening' if abs(y) <= 170 else 'end wall',
                    sx * (seam_x + dy * tilt), sy * y))
    return out


def report(cell):
    r = check(cell)
    free, fs, single = r['free'], r['faults'], r['single']
    print(f'{cell.title}: laser-enable interlock, exhaustive check (every reachable state from power-up)')
    print(f'  fault-free, dual channel: {free.states} reachable states; '
          f'{"VIOLATION " + str(free.bad) if free.bad else "invariant holds"}; from {"every one" if not free.stuck else f"all but {free.stuck}"} '
          f'the laser can come on again')
    failures = [(f, x.bad) for f, x in fs.items() if x.bad]
    print(f'  every single stuck channel ({len(fs)} faults), dual channel: '
          f'{"invariant holds in all" if not failures else f"{len(failures)} VIOLATIONS"} (up to {max(x.states for x in fs.values())} states each)')
    for f, bad in failures[:3]:
        print(f'     {f}: {bad}')
    print(f'  detection (Category 3): {sum(x.caught for x in fs.values())} of {len(fs)} stuck channels latch the fault in some '
          f'reachable state (a stuck channel is caught once the truth moves off its stuck value)')
    for name, bad in (('SINGLE channel', [(f'{f[0]} stuck at {f[2]}', x.bad) for f, x in single.items() if x.bad]),
                      ('NO RESTART LOCK-OUT', [('no fault', r['no_lockout'].bad)] if r['no_lockout'].bad else []),
                      *([("LOCK DOESN'T WAIT FOR THE ROBOT", [('no fault', r['no_still'].bad)] if r['no_still'].bad else [])] if cell.rated else [])):
        n = f'{len(bad)} of {len(single)} stuck faults are' if name.startswith('SINGLE') else 'the design is' if bad else 'nothing is'
        print(f'  control, {name}: {n} unsafe{" (the check can fail)" if bad else ": THE CHECK CANNOT FAIL"}')
        if bad:
            what, (path, v) = bad[0]
            print(f'     e.g. {what}: {" -> ".join(path)}  =>  {"; ".join(v)}')
    if cell is S4B:
        print(f'  station time, pallet in to pallet out (excl. transport): {sum(TIMING.values()):.1f} s '
              f'({", ".join(f"{k} {v:g}" for k, v in TIMING.items())}); the robot reaches its first hold while the '
              f'shutter closes. Against the 59 s takt (2.7, S).')
    ok = passed(r)
    if cell is S1B:
        beams = stray_beams()
        ok &= not any(w == 'pallet opening' for w, _, _ in beams)
        print('  the four beams with nothing in the press land on: ' + '; '.join(f'{w} (x {x:+.0f}, y {y:+.0f} mm)' for w, x, y in beams))
    print('  PASS' if ok else '  FAIL', flush=True)
    return ok


def main():
    names = sys.argv[1:] or list(CELLS)
    if set(names) - set(CELLS):
        sys.exit(f'cells: {", ".join(CELLS)}')
    return 0 if all([report(CELLS[n]) for n in names]) else 1


if __name__ == '__main__':
    raise SystemExit(main())
