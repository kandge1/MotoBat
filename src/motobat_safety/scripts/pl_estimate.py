#!/usr/bin/python3
"""ISO 13849-1 performance level of the line's safety functions, estimated. (refine pass, 29 Nov; S1b 1 Jan 2027)

    pl_estimate.py [--out data/safety/pl.json]           (pure Python)

Method and tables: SICK, Guide for Safe Machinery (7028282/2014-09-08), pp. 3-10 and 3-81 to 3-87,
read 29 Nov (ISO 13849-1 itself is not readable here: iso.org refuses automated reads):
  PLr        risk graph (p. 3-10, read off the figure): S1/S2 severity, F1/F2 frequency or duration
             of exposure, P1/P2 possibility of avoiding -> a..e.
  MTTFd      electromechanical parts from B10d: MTTFd = B10d / (0.1 n_op), n_op = d_op h_op C
             (switchings a year); capped at 100 years; low 3-10, medium 10-30, high 30-100 years.
  DC         none < 60 %, low 60-90, medium 90-99, high >= 99 %.  CCF: >= 65 points needed.
  subsystem  from category, MTTFd per channel and DC (chart p. 3-86): e.g. Cat. 3 reaches PL d with
             MTTFd medium + DC medium or MTTFd high + DC low; Cat. 4 (MTTFd high, DC high) is PL e.
             The guide's worked example (two contactors, positively guided contacts read back:
             DC 99 %, MTTFd capped at 100 y) is Cat. 4, PL e, PFHd 2.47e-8.
  combining  simplified: PL(low) = the lowest subsystem PL, n(low) = how many have it; table p. 3-82.
             detailed: PFHd adds up over the subsystems; PL from the PFHd bands (the chart's axis:
             e 1e-8..1e-7, d 1e-7..1e-6, c 1e-6..3e-6, b 3e-6..1e-5, a 1e-5..1e-4).
Components (manufacturers' data sheets, read 29 Nov):
  SICK microScan3 Core I/O MICS3-AAAZ40AZ1P01: Type 3, SIL 2, Cat. 3, PL d, PFHd 8.0e-8, T_M 20 y
  SICK Flexi Soft FX3-CPU000000: SIL 3, Cat. 4, PL e, PFHd 1.07e-9, T_M 20 y
  Yaskawa HC10DT: the robot controller's safety functions Cat. 3, PL d (TUV-certified) (Yaskawa
      HC10DT brochure); no PFHd published. The GP25's YRC1000 is taken to have the same functional
      safety unit and rating (A).
  (read 1 Jan 2027, for S1b)
  SICK TR110-SRUCAB1 guard locking, power to release: Cat. 4, PL e, PFHd 5.38e-9 (door position and locking), T_M 20 y
  SICK STR1-SASF03P8 transponder switch: Cat. 4, PL e, PFHd 5.1e-9, T_M 20 y; switched on up to 10 mm, off for
      sure only from 25 mm. So it suits a shutter or a side-plate head (80 mm stroke), not the press (opens 5 mm)
Where only a PL is known, the detailed method uses the top of that PL's PFHd band (conservative).
This is an estimate for the design, not a verification: a real one needs the certificates (the
robot's PFHd), the wiring, CCF scoring and ISO 13849-2 validation.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

PL_ORDER = 'abcde'
BANDS = {'a': (1e-5, 1e-4), 'b': (3e-6, 1e-5), 'c': (1e-6, 3e-6), 'd': (1e-7, 1e-6), 'e': (1e-8, 1e-7)}
SIMPLIFIED = {  # (PL low, n low > limit) -> achievable; p. 3-82
    'a': (3, 'a', None), 'b': (2, 'b', 'a'), 'c': (2, 'c', 'b'), 'd': (3, 'd', 'c'), 'e': (3, 'e', 'd')}
RISK_GRAPH = {('S1', 'F1', 'P1'): 'a', ('S1', 'F1', 'P2'): 'b', ('S1', 'F2', 'P1'): 'b', ('S1', 'F2', 'P2'): 'c',
              ('S2', 'F1', 'P1'): 'c', ('S2', 'F1', 'P2'): 'd', ('S2', 'F2', 'P1'): 'd', ('S2', 'F2', 'P2'): 'e'}
REPO = Path(__file__).resolve().parents[3]


def mttfd_from_b10d(b10d, d_op, h_op, per_hour):
    """Years; capped at 100 (the guide: the useful maximum)."""
    return min(b10d / (0.1 * d_op * h_op * per_hour), 100.0)


def mttfd_range(y):
    return 'high' if y >= 30 else 'medium' if y >= 10 else 'low' if y >= 3 else 'not acceptable'


def pl_of_pfhd(p):
    for pl in 'edcba':
        lo, hi = BANDS[pl]
        if p < hi:
            return pl
    return '-'


def simplified(pls):
    low = min(pls, key=PL_ORDER.index)
    n = sum(p == low for p in pls)
    limit, ok, worse = SIMPLIFIED[low]
    return ok if n <= limit else (worse or '-')


def ge(a, b):
    return PL_ORDER.index(a) >= PL_ORDER.index(b)


# -- the safety functions -----------------------------------------------------------------------------
CYCLE_S = 55.8                                    # line cycle (3.7): the laser enable switches once a module
D_OP, H_OP = 365, 24                              # A: a line running round the clock (the guide's example: 220, 16)
WELDS = 24                                        # at S4b the enable falls at each move to the next weld, 24 times a module
CONTACTOR_B10D = 2.6e6                            # the guide's example contactor (manufacturer's figure there)


def functions():
    per_h = 3600.0 / CYCLE_S
    m = mttfd_from_b10d(CONTACTOR_B10D, D_OP, H_OP, per_h)
    worn = mttfd_from_b10d(CONTACTOR_B10D, D_OP, H_OP, WELDS * per_h)
    contactors = dict(name='two safety contactors, contacts read back (EDM)', pl='e' if m >= 30 else 'd',
                      pfhd=None, src=f'Cat. 4: B10d {CONTACTOR_B10D:.1e} (guide example), {per_h:.0f} switchings/h, '
                                     f'{D_OP} d x {H_OP} h -> MTTFd {m:.0f} y ({mttfd_range(m)}), DC 99 % (positively '
                                     'guided, read back): PL e (chart: Cat. 4 with MTTFd high, DC high)')
    scanner = dict(name='SICK microScan3 Core I/O', pl='d', pfhd=8.0e-8, src='data sheet MICS3-AAAZ40AZ1P01')
    flexi = dict(name='SICK Flexi Soft FX3-CPU000000', pl='e', pfhd=1.07e-9, src='data sheet FX3-CPU000000')
    hc10dt = dict(name='HC10DT controller safety unit (stop)', pl='d', pfhd=None, src='Yaskawa HC10DT brochure: Cat. 3 PL d')
    gp25 = dict(name='GP25 controller safety unit (weld-zone standstill)', pl='d', pfhd=None,
                src='A: same FSU rating as the HC10DT controller')
    enable = dict(name="the laser source's own safe enable input (no contacts)", pl='e', pfhd=None,
                  src=f'requirement (A): Cat. 4 / PL e, driven by the Flexi Soft\'s electronic outputs; no laser chosen. Contactors '
                      f'would switch {WELDS} times a module here: MTTFd {worn:.1f} y ({mttfd_range(worn)})')
    door = dict(name='guard-locking switch, laser cell door', pl='e', pfhd=None,
                src='requirement (A): a Cat. 4 / PL e guard-locking device; no product chosen')
    shutters = dict(name='laser-rated pallet shutters, closed positions (2 x dual channel)', pl='e', pfhd=None,
                    src='requirement (A): Cat. 4 position monitoring, like the door; no product chosen')
    lock = dict(name='SICK TR110 Lock, maintenance door', pl='e', pfhd=5.38e-9, src='data sheet TR110-SRUCAB1')
    str1 = lambda what: dict(name=f'SICK STR1, {what}', pl='e', pfhd=5.1e-9, src='data sheet STR1-SASF03P8')  # noqa: E731
    press = dict(name='press closed on the stack (two switches)', pl='e', pfhd=None,
                 src='requirement (A): must notice an opening of less than 5 mm; no product chosen')
    return [
        dict(name='SF1: S3 protective stop on a person in the guarded opening (SSM, 3.5)',
             risk=[('S2', 'F1', 'P2', 'operators enter now and then (inspection, clearing a jam)'),
                   ('S2', 'F2', 'P2', 'operators enter often or stay long')],
             chain=[scanner, hc10dt],
             note='the scanner OSSDs wired to the robot controller\'s safety inputs (no safety PLC)'),
        dict(name='SF2: S4b laser emission only with the cell closed (3.5b)',
             risk=[('S2', 'F1', 'P2', 'the door is opened for maintenance only; shutters cycle with the line but '
                                     'nobody stands at them (the line is fenced)'),
                   ('S2', 'F2', 'P2', 'if people worked at the shutters')],
             chain=[door, shutters, gp25, flexi, enable],
             note='3.5b\'s logic in a Flexi Soft; the enable follows the robot\'s standstill, 24 times a module'),
        dict(name='SF2b: the same with the beam kept in by the enclosure alone (the GP25\'s pose not a safety input)',
             risk=[('S2', 'F1', 'P2', 'as SF2')],
             chain=[door, shutters, flexi, contactors],
             note='the guard must then be rated to contain the beam on its own (IEC 60825-4); not sized here'),
        dict(name='SF2c: the GP25 moves only with the door locked, and the door opens only once it stands (1 Jan 2027)',
             risk=[('S2', 'F1', 'P2', 'the door is opened for maintenance only')],
             chain=[door, flexi, gp25],
             note='the same logic: the robot\'s permission to move, and its standstill before the lock lets go'),
        dict(name='SF3: S1b laser emission only with the cell closed and the work in the press (1 Jan 2027)',
             risk=[('S2', 'F1', 'P2', 'the doors are opened for maintenance only: the side plates are loaded from outside, '
                                     'through channels that are light-tight by their shape'),
                   ('S2', 'F2', 'P2', 'if a door were opened to refill them, as first drawn (16 a side: every 15 min)')],
             chain=[lock, lock, str1('pallet shutter closed'), str1('pallet shutter closed'), str1('side-plate head forward'),
                    str1('side-plate head forward'), press, flexi, contactors],
             note='the same logic in a Flexi Soft; no robot, so nothing in the chain is limited to PL d'),
    ]


def assess(f):
    pls = [s['pl'] for s in f['chain']]
    simp = simplified(pls)
    pfhd = sum(s['pfhd'] if s['pfhd'] is not None else BANDS[s['pl']][1] for s in f['chain'])
    det = pl_of_pfhd(pfhd)
    known = all(s['pfhd'] is not None for s in f['chain'])
    rows = []
    for S, F, P, why in f['risk']:
        plr = RISK_GRAPH[(S, F, P)]
        rows.append(dict(S=S, F=F, P=P, why=why, PLr=plr, meets_simplified=ge(simp, plr), meets_detailed=ge(det, plr)))
    known_sum = sum(s['pfhd'] for s in f['chain'] if s['pfhd'] is not None)
    budget = {pl: BANDS[pl][1] - known_sum for pl in 'de'}      # what the parts without a PFHd may share
    return dict(name=f['name'], note=f['note'], chain=f['chain'], simplified=simp, pfhd_sum=pfhd,
                pfhd_all_known=known, detailed=det, risk=rows, budget_for_unknown=budget,
                unknown=[s['name'] for s in f['chain'] if s['pfhd'] is None])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', type=Path, default=REPO / 'data/safety/pl.json')
    a = ap.parse_args()
    print(f"check (the guide's example): MTTFd = 2.6e6 / (0.1 x 220 x 16 x 1) = {2.6e6 / (0.1 * 220 * 16 * 1):.0f} y (guide: 7,386)")
    out = []
    for f in functions():
        r = assess(f)
        out.append(r)
        print(f'\n{r["name"]}  ({r["note"]})')
        for s in r['chain']:
            p = f'PFHd {s["pfhd"]:.2e}' if s['pfhd'] is not None else f'PFHd <= {BANDS[s["pl"]][1]:.0e} (top of PL {s["pl"]})'
            print(f'   {s["name"]:58s} PL {s["pl"]}  {p}   [{s["src"]}]')
        print(f'   simplified: PL {r["simplified"]}; detailed: PFHd {"" if r["pfhd_all_known"] else "<= "}{r["pfhd_sum"]:.2e} -> PL {r["detailed"]}')
        if r['unknown']:
            print(f'   PFHd budget left for the parts without a published PFHd ({len(r["unknown"])}): PL d {r["budget_for_unknown"]["d"]:.2e}, '
                  f'PL e {r["budget_for_unknown"]["e"]:.2e} in total')
        for x in r['risk']:
            print(f'   PLr {x["PLr"]} ({x["S"]} {x["F"]} {x["P"]}: {x["why"]}): '
                  f'{"met" if x["meets_simplified"] else "NOT met"} (simplified), {"met" if x["meets_detailed"] else "NOT met"} (detailed)')
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
