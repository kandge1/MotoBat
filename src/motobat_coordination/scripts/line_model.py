"""Pallet indexing on the line: who may move when, and the line cycle it gives. (refine pass, 29 Nov)

Pure Python (no ROS): line_cycle.py drives it live (jobs on the seven arms, real time) and replays
it in machine time; test_line_model.py holds it to hand-worked cases.

The conveyor (S: Bosch Rexroth TS 2plus, boschrexroth.com/en/us/c/transfer-system-ts-2plus/, read
29 Nov: "Conveyor speed: 6/9/12/15/18 m/min", pallets up to 240 kg, 160 x 160 to 1,200 x 1,200 mm;
ours is 405 x 201 mm) is an accumulation conveyor: the belt runs, stoppers hold pallets. Positions,
in line order: for each station a WAIT position (a stopper `wait_m` upstream of the stop: the next
pallet queues there; none for the stations in `no_wait`, whose pallet comes straight from the stop before)
and its STOP, then OUT (the outfeed, always free). A pallet moves from one
position to the next when
    the next position is free (one pallet per position), and
    it is not at a stop with its job still running (the station releases it with the arm home).
It frees the position it leaves once it has moved its own length plus a gap (`clear_m`) and
arrives after   distance / speed + settle   (the stopper catches it; `settle_s`, A). Where the
segment passes under a line-scan gate the pallet does the gate's `scan_m` at `scan_speed`
(the profile pitch needs a steady speed; 2.7: 0.37 m at 0.10 m/s = 3.7 s).
New pallets: the infeed buffer always has an empty one waiting at S1's WAIT (A).
A job starts when a pallet arrives at a stop. Times are whatever the caller's clock says.
"""
from __future__ import annotations

from dataclasses import dataclass, field

SPEED = 0.30          # m/s: 18 m/min, the TS 2plus's fastest belt speed (S)
SCAN_SPEED = 0.10     # m/s: the fixed line-scan pass (defectgen; 2.7)
SCAN_M = 0.37         # m under the gate per module (2.7: 3.7 s)
WAIT_M = 0.50         # m: the queue stopper upstream of each stop (A)
CLEAR_M = 0.45        # m: pallet 0.405 + a 45 mm gap before the position behind it is free (A)
SETTLE_S = 0.5        # s: stopper catches the pallet, it settles (A)


@dataclass
class Pallet:
    pid: int
    pos: int                          # index into Line.positions
    moving_to: int | None = None
    arrive_t: float | None = None
    entered_t: float = 0.0
    left_t: float | None = None
    log: list = field(default_factory=list)


class Line:
    def __init__(self, stops, gates=(), speed=SPEED, scan_speed=SCAN_SPEED, scan_m=SCAN_M,
                 wait_m=WAIT_M, clear_m=CLEAR_M, settle_s=SETTLE_S, n_pallets=1, no_wait=()):
        """stops: [(station, x m)] in line order. gates: [x m] of line-scan gates. no_wait: stations without
        a queue place (the laser enclosures: a pallet waiting 0.5 m upstream would stand in the doorway, and
        the shutter has to close)."""
        self.positions = []
        for st, x in stops:
            self.positions += ([] if st in no_wait else [('wait', st, x - wait_m)]) + [('stop', st, x)]
        self.positions.append(('out', None, stops[-1][1] + 1.0))
        self.gates = list(gates)
        self.speed, self.scan_speed, self.scan_m = speed, scan_speed, scan_m
        self.clear_m, self.settle_s = clear_m, settle_s
        self.n_total, self.n_entered = n_pallets, 0
        self.pallets: list[Pallet] = []
        self.occupied: dict[int, int] = {}       # position -> pallet id (incl. one being left until clear)
        self.free_at: dict[int, float] = {}      # position -> time it becomes free (pallet leaving)
        self.job: dict[int, str] = {}            # stop position -> 'working' | 'done'
        self.done: list[Pallet] = []

    # -- geometry ---------------------------------------------------------------------------------
    def seg_time(self, a, b):
        """Travel time from position a to position b (consecutive)."""
        x0, x1 = self.positions[a][2], self.positions[b][2]
        under = self.scan_m * sum(x0 < g <= x1 for g in self.gates)      # the whole scan inside the segment
        return (x1 - x0 - under) / self.speed + under / self.scan_speed + self.settle_s

    def clear_time(self):
        return self.clear_m / self.speed

    def x_of(self, p: Pallet, now):
        if p.moving_to is None:
            return self.positions[p.pos][2]
        x0, x1 = self.positions[p.pos][2], self.positions[p.moving_to][2]
        t_seg = self.seg_time(p.pos, p.moving_to)
        f = min(1.0, max(0.0, 1.0 - (p.arrive_t - now) / t_seg))
        return x0 + f * (x1 - x0)

    # -- the rules ------------------------------------------------------------------------------
    def job_done(self, pos, now):
        self.job[pos] = 'done'

    def is_free(self, pos, now):
        if self.positions[pos][0] == 'out':
            return True
        if pos in self.occupied:
            return False
        return True

    def advance(self, now):
        """Apply every move the rules allow at time `now`. Returns the jobs to start:
        [(station, pallet id, stop position)]."""
        starts = []
        changed = True
        while changed:
            changed = False
            for pos, t in list(self.free_at.items()):            # pallets that have cleared
                if t <= now + 1e-9:
                    del self.free_at[pos]
                    self.occupied.pop(pos, None)
                    changed = True
            for p in self.pallets:                                 # arrivals
                if p.moving_to is not None and p.arrive_t <= now + 1e-9:
                    p.pos, p.moving_to = p.moving_to, None
                    p.log.append((p.arrive_t, 'at', self.positions[p.pos][:2]))
                    kind, st, _ = self.positions[p.pos]
                    if kind == 'stop':
                        self.job[p.pos] = 'working'
                        starts.append((st, p.pid, p.pos))
                    if kind == 'out':
                        p.left_t = p.arrive_t
                        self.occupied.pop(p.pos, None)
                        self.done.append(p)
                    changed = True
            self.pallets = [p for p in self.pallets if p.left_t is None]
            if self.n_entered < self.n_total and self.is_free(0, now):   # infeed: a new pallet at S1's WAIT
                p = Pallet(self.n_entered, 0, entered_t=now)
                p.log.append((now, 'entered', self.positions[0][:2]))
                self.n_entered += 1
                self.pallets.append(p)
                self.occupied[0] = p.pid
                changed = True
            for p in sorted(self.pallets, key=lambda q: -q.pos):     # departures, downstream first
                if p.moving_to is not None:
                    continue
                kind = self.positions[p.pos][0]
                if kind == 'stop' and self.job.get(p.pos) != 'done':
                    continue
                nxt = p.pos + 1
                if not self.is_free(nxt, now):
                    continue
                if kind == 'stop':
                    del self.job[p.pos]
                p.moving_to, p.arrive_t = nxt, now + self.seg_time(p.pos, nxt)
                p.log.append((now, 'leaves', self.positions[p.pos][:2]))
                self.free_at[p.pos] = now + self.clear_time()
                if self.positions[nxt][0] != 'out':
                    self.occupied[nxt] = p.pid
                changed = True
        return starts

    def next_event(self):
        """Earliest time something changes without a job finishing (an arrival or a position clearing)."""
        ts = [p.arrive_t for p in self.pallets if p.moving_to is not None] + list(self.free_at.values())
        return min(ts) if ts else None


def replay(stops, gates, job_s, n_pallets, **kw):
    """The line in machine time: job_s[station] = seconds per job (motion + process, or a list per
    pallet). Returns (line, events) with events [(t, kind, station, pallet)]."""
    line = Line(stops, gates, n_pallets=n_pallets, **kw)
    running = {}                                       # stop position -> (t_end, station, pallet)
    events, now = [], 0.0
    for st, pid, pos in line.advance(now):
        running[pos] = (now + _dur(job_s, st, pid), st, pid)
        events.append((now, 'job_start', st, pid))
    while line.pallets or line.n_entered < line.n_total:
        cands = [v[0] for v in running.values()]
        ne = line.next_event()
        if ne is not None:
            cands.append(ne)
        if not cands:
            raise RuntimeError('deadlock: nothing moving, nothing working')
        now = min(cands)
        for pos, (t_end, st, pid) in list(running.items()):
            if t_end <= now + 1e-9:
                line.job_done(pos, now)
                events.append((now, 'job_end', st, pid))
                del running[pos]
        for st, pid, pos in line.advance(now):
            running[pos] = (now + _dur(job_s, st, pid), st, pid)
            events.append((now, 'job_start', st, pid))
    return line, events


def _dur(job_s, st, pid):
    v = job_s[st]
    return v[min(pid, len(v) - 1)] if isinstance(v, (list, tuple)) else v


def summary(line, events, warmup=2):
    """Per pallet lead time; steady-state cycle (mean gap between consecutive exits after `warmup`
    pallets); per station: busy s per pallet and the share of the cycle it is busy."""
    exits = sorted(p.left_t for p in line.done)
    gaps = [b - a for a, b in zip(exits[warmup:], exits[warmup + 1:])]
    cycle = sum(gaps) / len(gaps) if gaps else float('nan')
    lead = [p.left_t - p.entered_t for p in line.done]
    busy = {}
    starts = {}
    for t, kind, st, pid in events:
        if kind == 'job_start':
            starts[(st, pid)] = t
        elif kind == 'job_end':
            busy.setdefault(st, []).append(t - starts[(st, pid)])
    return dict(cycle_s=cycle, exits=exits, lead_s=lead,
                busy_s={st: sum(v) / len(v) for st, v in busy.items()},
                utilisation={st: (sum(v) / len(v)) / cycle for st, v in busy.items()} if gaps else {})
