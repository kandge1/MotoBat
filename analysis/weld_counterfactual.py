"""What each pre-weld dataset case would have done to the welds had it gone on. (task 3.4 refine)

    mb-venv; python -m analysis.weld_counterfactual [--dataset ../MotoBat/data/dataset] [--out data/decision/weld_counterfactual.json]

A pre_busbar or pre_weld case of dataset 1 is one module with one injected defect, inspected at the
station before the weld. The station's report decides PASS or REWORK (line_rules.py). To credit a
REWORK with what it prevented, and to cost an escape, we need what the weld would have done: the
same module, same injected defect (case.json params: the injector's true parameters, so no draw is
repeated), built on to post_weld (busbar carrier placed, settled, welded). weld.py labels each seam
whose busbar-to-terminal gap passes weld_gap_ok with its consequences (underfill, undercut,
lack_of_fusion past weld_gap_fusion, burn_through past weld_gap_hole) and with the upstream defect
that caused them (`cause`).

Output per case: the weld consequences by class and the number of seams that got any (a seam = one
of the 48 stitches; two labels at one location are one seam), plus the seams with lack_of_fusion or
burn_through, which no surface sensor sees after the weld. decision_check.py --credit joins these with
the line's decisions. Read only on the dataset; defectgen is used, not changed.
"""
from __future__ import annotations

import argparse
import json
import time
from collections import Counter
from pathlib import Path

import numpy as np
from defectgen import defects as D
from defectgen.config import load
from defectgen.module import injected_plan
from defectgen.parts import load_all

WELD = ('weld_underfill', 'weld_undercut', 'lack_of_fusion', 'burn_through')
HIDDEN = ('lack_of_fusion', 'burn_through')


def injector(c: dict):
    """The case's injector, rebuilt from its recorded true parameters (dataset.injector's choices)."""
    f, p = c['family'], c['params']
    if f == 'cell_shift':
        return D.cell_placement(p['k'], dx=p['dx'], dy=p['dy'])
    if f == 'cell_yaw':
        return D.cell_placement(p['k'], dtheta_deg=p['dtheta_deg'])
    if f == 'terminal_height':
        return D.terminal_height(p['k'], p['polarity'], p['dz'])
    if f == 'terminal_tilt':
        return D.terminal_tilt(p['k'], p['polarity'], p['deg'], axis=p['axis'])
    if f == 'missing_cell':
        return D.missing_cell(p['k'])
    if f == 'reversed_polarity':
        return D.reversed_polarity(p['k'])
    if f == 'missing_pad':
        return D.missing_pad(p['k'])
    if f == 'fod':
        return D.fod(tuple(p['centre']), radius=p['radius'])
    if f == 'handling_damage':
        ref = tuple(p['ref'])
        if p['target'] == 'side_plate_outer':
            direction = (0.0, 1.0 if ref[1] == 'left' else -1.0, 0.0)
        else:
            direction = (0.0, 0.0, -1.0)
        return D.handling_damage(ref, depth=p['depth'], radius=p['radius'], centre=tuple(p['centre']),
                                 direction=direction)
    if f == 'busbar_shift':
        return D.busbar_pose(p['busbar'], dx=p['dx'], dy=p['dy'])
    if f == 'busbar_liftoff':
        return D.busbar_liftoff(p['busbar'], gap=p['gap'])
    if f == 'carrier_seating':
        return D.carrier_seating(p['dz'])
    raise ValueError(f'no injector for {f}')


def consequences(plan) -> dict:
    by_cls = Counter(d.cls for d in plan.defects if d.cls in WELD)
    seams = {tuple(round(v, 2) for v in d.location) for d in plan.defects if d.cls in WELD}
    hidden = {tuple(round(v, 2) for v in d.location) for d in plan.defects if d.cls in HIDDEN}
    causes = sorted({d.cause for d in plan.defects if d.cls in WELD and d.cause})
    # Each busbar's tilt beyond its carrier's (rad, small-angle from the rotation's z row). A busbar
    # follows its carrier unless something under it lifts it; a large one is checked by hand (27 Nov:
    # a 0.1 mm chip under the carrier left busbar 0 at 85 mrad while busbars 1-4 sat at the carrier's
    # 0.88: a settle artifact, flagged rather than credited).
    carrier = [p for p in plan.placements if p.ref[0] == 'carrier' and p.present]
    ct = carrier[0].transform[2, :2] if carrier else np.zeros(2)
    tilt = {str(p.ref[1]): float(1e3 * np.hypot(*(p.transform[2, :2] - ct)))
            for p in plan.placements if p.ref[0] == 'busbar' and p.present}
    return dict(seams=len(seams), hidden_seams=len(hidden), by_cls=dict(by_cls), causes=causes,
                busbar_tilt_mrad=tilt, max_seam_gap=float(max((sm.gap for sm in plan.seams), default=0.0)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--dataset', type=Path, default=Path('../MotoBat/data/dataset'))
    ap.add_argument('--out', type=Path, default=Path('data/decision/weld_counterfactual.json'))
    ap.add_argument('--limit', type=int, default=0, help='first N cases only (timing)')
    ap.add_argument('--redo-damaged', action='store_true', help='rebuild the cases that had weld damage (adds the poses)')
    a = ap.parse_args()
    cfg = load()
    parts = load_all(cfg)
    out = json.loads(a.out.read_text()) if a.out.exists() else {}
    todo = []
    for tier in ('pod', 'clean'):
        for f in sorted((a.dataset / tier).glob('*/*/case.json')):
            c = json.loads(f.read_text())
            if c['stage'] in ('pre_busbar', 'pre_weld'):
                todo.append((f'{tier}/{c["family"]}/{c["name"]}', c))
    todo = todo[:a.limit] if a.limit else todo
    for i, (key, c) in enumerate(todo):
        if key in out and not (a.redo_damaged and out[key].get('seams', 0) > 0 and 'busbar_tilt_mrad' not in out[key]):
            continue
        t = time.perf_counter()
        try:
            inj = [] if c['truth'] == 'clean' else [injector(c)]
            row = consequences(injected_plan('post_weld', cfg, c['seed'], inj, parts))
        except ValueError as e:                      # the module cannot be built on (a refused settle)
            row = dict(error=str(e))
        row.update(truth=c['truth'], stage=c['stage'], seconds=round(time.perf_counter() - t, 1))
        out[key] = row
        print(f'[{i + 1}/{len(todo)}] {key}: {row}', flush=True)
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(out, indent=1))      # every case: a stopped run resumes
    print(f'{len(out)} cases -> {a.out}')


if __name__ == '__main__':
    main()
