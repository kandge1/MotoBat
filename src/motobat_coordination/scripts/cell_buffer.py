"""The cells waiting at S1: twelve pockets on a turning ring, so that the GP7 can take them in any order.
(1 Jan 2027; plain numpy)

Why the order matters. Squeezed to a fixed length, a cell ends up where the thicknesses of the cells before it
put it (stack_press.py). Cells in arrival order drift up to 0.81 mm (3 sigma) off their places. If a thick cell
is followed by a thin one the errors cancel, and the same twelve cells stay within 0.2 mm.

How it works on the line:
  - Every cell's thickness is read on the loading lane, before it goes into a pocket (GAUGE_SD, A).
  - A full ring is one module. Its order is fixed before the first cell is taken (stack_press.best_order).
  - The GP7 always picks at the same point: the ring turns the wanted pocket to it. So the robot's path, the
    infeed camera and the pick laser do not change.
  - While the GP7 is away placing, the ring turns the emptied pocket to the loader (LOAD_AT round from the pick
    point), takes a new cell for the NEXT module, and turns the next wanted pocket to the pick point.

Times (A): the ring starts and stops at ACC, chosen so that a standing cell does not slide (0.25 m out that is
3 m/s^2; a cell on plastic holds about 5), and the loader needs LOAD_S. swap_s() is the whole exchange.
"""
from __future__ import annotations

import math

import numpy as np

from stack_press import CELL_T, N, best_order, press

GAUGE_SD = 0.01                     # mm, the thickness gauge (A)
ACC, V_MAX = 12.0, 6.0              # rad/s^2, rad/s (A)
LOAD_S = 0.6                        # s, the loader puts a cell into the pocket (A)
STEP = 360.0 / N                    # deg between pockets
LOAD_AT = 90.0                      # deg from the pick point to the loader


def turn_s(deg):
    """Time to turn the ring by deg, from rest to rest."""
    a = math.radians(abs(deg))
    if a < V_MAX ** 2 / ACC:
        return 2 * math.sqrt(a / ACC)
    return a / V_MAX + V_MAX / ACC


def shortest(deg):
    """The same turn the short way round, -180 .. 180 deg."""
    return (deg + 180.0) % 360.0 - 180.0


class CellBuffer:
    """Pocket p sits at p * STEP on the ring; `angle` is how far the ring is turned (deg)."""

    def __init__(self, rng, thickness_sd, gauge_sd=GAUGE_SD, ordered=True):
        self.rng, self.sd, self.gauge_sd, self.ordered = rng, thickness_sd, gauge_sd, ordered
        self.cells = [self.new_cell() for _ in range(N)]             # per pocket: (true, measured) thickness
        self.angle, self.order, self.module = 0.0, None, None

    def new_cell(self):
        t = CELL_T + self.rng.normal(0, self.sd)
        return t, t + self.rng.normal(0, self.gauge_sd)

    def start_module(self):
        """Fix the order of the twelve cells now on the ring. Returns the turn to the first one (deg)."""
        measured = np.array([c[1] for c in self.cells])
        self.order = best_order(measured) if self.ordered else np.arange(N)
        self.module = np.array([self.cells[p][0] for p in self.order])     # true thicknesses, as they will stand
        self.arrival = np.array([c[0] for c in self.cells])
        return self.turn_to(int(self.order[0]))

    def turn_to(self, pocket, place=0.0):
        """Turn the ring until `pocket` is `place` deg round from the pick point. Returns the turn (deg)."""
        d = shortest(place - pocket * STEP - self.angle)
        self.angle += d
        return d

    def swap(self, k):
        """Cell k (0-based) has just been taken: refill its pocket, bring the next one. Returns
        ([(turn deg, s), ('load', s), (turn deg, s)], total s)."""
        p = int(self.order[k])
        d1 = self.turn_to(p, LOAD_AT)
        self.cells[p] = self.new_cell()                              # belongs to the next module
        steps = [(d1, turn_s(d1)), ('load', LOAD_S)]
        if k + 1 < N:
            d2 = self.turn_to(int(self.order[k + 1]))
            steps.append((d2, turn_s(d2)))
        return steps, sum(s for _, s in steps)

    def worst_x(self):
        """Largest position error along the line after the squeeze (mm): (as ordered, in arrival order)."""
        return tuple(float(np.abs(press(t)[0]).max()) for t in (self.module, self.arrival))
