"""Squeezing the cell stack between its end plates: where the cells end up. (1 Jan 2027; plain numpy)

Why this is arithmetic and not a physics engine. Seen along the line the stack is a row of stiff blocks
(the cells) with a soft spring between each pair (the foam pads):

    plate A | cell 1 |~| cell 2 |~| ... |~| cell 12 | plate B
                      pad 1                          squeezed with about 3 kN (S, batterydesign.net)

Every pad carries the same force F (each cell is pushed equally from both sides or it would move), so each
pad is F / K_PAD shorter than its free thickness. A cell's position is then just the sum of everything
between it and plate A. Gazebo with the pads as springs gives the same lengths to 0.0002 mm; with the
parts as rigid boxes in contact it lets them sink up to several mm into each other (analysis/gazebo_squeeze.py).

Two ways to stop the press:
    'length'   close until the end plates are 355.0 mm apart (a hard stop). The force then varies a little,
               and the total thickness error is shared out over the 11 pads.
    'force'    close until the force is 3 kN. The length then varies, and every error adds up from plate A.

What the robot did along the line is erased: the floor's friction on a cell is a few newtons against the
pads' 6000 N per mm. It can hold a cell off its balance point by at most FRICTION / (2 K_PAD), 0.3 um, and
turned by about a thousandth of a degree (yaw_left). Across the line (y) nothing moves the cells: y stays as placed.

Assumed (A): pad free thickness 2.0 mm (1.5 mm once squeezed: module_spec.md 5), a linear pad, flat and
parallel cell faces. A wedge-shaped cell or an uneven pad would leave some yaw; no number exists for it.
"""
from __future__ import annotations

import math

import numpy as np

CELL_T, CELL_W, PAD_T, N = 26.5, 148.0, 1.5, 12      # mm (module_spec.md)
FORCE = 3000.0                                       # N (S)
PAD_FREE = 2.0                                       # mm (A)
K_PAD = FORCE / (PAD_FREE - PAD_T)                   # N/mm: 6000
FRICTION = 0.5 * 0.85 * 9.81                         # N per cell (friction coefficient 0.5, A)
NOMINAL = (np.arange(N) - (N - 1) / 2) * (CELL_T + PAD_T)


def press(thickness, stop='length'):
    """thickness: cells' real thicknesses (mm), shape (..., 12), in order from plate A.
    Returns (x error of each cell from its nominal place, mm; press force, N; module length error, mm)."""
    e = np.asarray(thickness, float) - CELL_T
    total = e.sum(-1, keepdims=True)
    if stop == 'length':
        squeeze = -total / (N - 1)                   # each pad's extra thickness: the cells' total error, shared
        force = FORCE + K_PAD * total[..., 0] / (N - 1)
        length = np.zeros(e.shape[:-1])
    elif stop == 'force':
        squeeze = np.zeros_like(total)
        force = np.full(e.shape[:-1], FORCE)
        length = total[..., 0]
    else:
        raise ValueError(stop)
    x = np.cumsum(e, -1) - e / 2 + np.arange(N) * squeeze
    return x, force, length


def yaw_left(yaw_deg):
    """The yaw a cell keeps after the squeeze. A turned cell presses one edge of its pads harder; the pads
    push back with K_PAD * W^2 / 12 per radian, each side, until floor friction can hold what is left."""
    k_turn = 2 * K_PAD * CELL_W ** 2 / 12            # N mm/rad
    hold = math.degrees(FRICTION * CELL_W / 4 / k_turn)          # friction acts over the cell's length
    return np.sign(yaw_deg) * np.minimum(np.abs(yaw_deg), hold)


PLATE_L, PLATE_H, PLATE_T_SIDE = 355.0, 101.0, 1.5     # mm, a side plate (module_spec.md)
E_ALU = 69e3                                         # N/mm^2 (textbook; steel, 3x stiffer, stretches a third as much)


def side_plates(force=FORCE, e=E_ALU):
    """Once the press opens, the two side plates hold the stack: each pulls with half the force. Returns
    (how much the stack springs back, mm; the pull in the plates, N/mm^2). Stretch = F L / (E A)."""
    stress = force / (2 * PLATE_H * PLATE_T_SIDE)
    return stress * PLATE_L / e, stress


def best_order(thickness, tries=300, rng=None):
    """An order for 12 already measured cells that keeps the running error small: start from the best of
    `tries` random orders and swap pairs while it helps. Returns the indices, plate A first."""
    rng = rng or np.random.default_rng(0)
    t = np.asarray(thickness, float)
    orders = np.array([rng.permutation(N) for _ in range(tries)])
    score = lambda o: np.abs(press(t[o])[0]).max(-1)  # noqa: E731
    best = orders[np.argmin(score(orders))]
    i, j = np.triu_indices(N, 1)
    while True:
        cand = np.repeat(best[None], len(i), 0)
        r = np.arange(len(i))
        cand[r, i], cand[r, j] = best[j], best[i]
        s = score(cand)
        if s.min() >= score(best[None])[0] - 1e-9:
            return best
        best = cand[np.argmin(s)]
