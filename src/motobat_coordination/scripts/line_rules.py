"""What the line does with a module after an inspection: PASS, REWORK, REJECT or HOLD. (task 3.4 refine)

Pure Python (no ROS): the same rules run in line_decision.py on DefectReport messages and in
decision_check.py on the 1.7 dataset's reports, where every module's truth is known.

The rules (module_spec.md §8: reject/rework at stations 6 and 8, BEFORE the irreversible weld at 9;
correction/loop.py DECISION, task 1.12):
  INCOMPLETE              HOLD     a feature the station never saw is not a pass
  NOK, before the weld    REWORK   cell placement/height/tilt/polarity/missing: before the carrier;
                                   busbar pose/lift-off, carrier seating: before the weld
  NOK, after the weld     REJECT   (or offline repair): a weld cannot be undone in line
  OK, but inside a guard band on a quantity placement cannot fix (adjacent terminal height before
                          the carrier; busbar-to-terminal gap before the weld)   REWORK
  otherwise               PASS
Guard bands (1.12, guard_band_rates): a reading within `guard` of the tolerance is reworked, trading
false rework for fewer escapes into the weld. Widths are config (A); with dataset 1's ideal gauges
(height sigma ~0.01 um on the arm) 2 sigma barely moves anything: the layer matters, the band
matters once v4's realistic gauges arrive.
"""
from __future__ import annotations

PASS, REWORK, REJECT, HOLD = 'PASS', 'REWORK', 'REJECT', 'HOLD'

# correction/loop.py DECISION (1.12), repeated here so the node needs no numpy package on its path
DECISION = {
    'cell_placement': 'rework before carrier: re-place the cell (the loop corrects the cells after it)',
    'terminal_height': 'rework before carrier: reseat or swap the cell / pad (placement cannot fix height)',
    'terminal_tilt': 'rework before carrier: reseat the cell (placement cannot fix tilt)',
    'missing_cell': 'rework before carrier: place the cell',
    'reversed_polarity': 'rework before carrier: turn the cell',
    'busbar_pose': 'rework before weld: re-place the busbar carrier',
    'busbar_liftoff': 'rework before weld: re-seat the carrier (the gap decides the weld)',
    'carrier_seating': 'rework before weld: re-seat the carrier',
}
TOL = dict(height=0.10, gap=0.15)          # mm: detect.yaml terminal.height_tol (S), busbar.gap_tol (A)
GUARD = dict(height=0.00002, gap=0.0)      # mm: 2 sigma of 1.9's arm height gauge (~0.01 um); gap: none (A)


def decide(report: dict, stage: str, guard: dict = GUARD, tol: dict = TOL):
    """report: a defectgen report dict (result, findings, measurements). Returns (action, reasons)."""
    result = report.get('result', 'OK')
    reasons = []
    if result == 'INCOMPLETE':
        return HOLD, ['a feature was not seen: hold for review']
    if result == 'NOK':
        classes = sorted({f['cls'] for f in report.get('findings', [])})
        if stage == 'post_weld':
            return REJECT, [f'{c}: reject or repair offline (after the weld)' for c in classes]
        return REWORK, [f'{c}: {DECISION.get(c, "hold for review: no rule for this class")}' for c in classes]
    m = report.get('measurements', {}) or {}
    if stage == 'pre_busbar':
        for a in m.get('adjacent_dh', []) or []:
            if abs(a.get('dh', 0.0)) > tol['height'] - guard['height']:
                reasons.append(f'terminal height guard band: pins {a.get("pins")} dh {a["dh"]:+.4f} mm')
    if stage == 'pre_weld':
        for k, g in (m.get('gaps', {}) or {}).items():
            if g.get('gap', 0.0) > tol['gap'] - guard['gap']:
                reasons.append(f'gap guard band: {k} {g["gap"]:.4f} mm')
    if reasons:
        return REWORK, reasons
    return PASS, []
