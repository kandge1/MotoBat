#!/usr/bin/python3
"""Score the line's reject/rework rules (line_rules.py) on the 1.7 dataset, where every module's truth
is known. (task 3.4 refine)

    decision_check.py [--dataset ../MotoBat/data/dataset]      (read only; dataset 1 = v3)

For every case of the pod and clean tiers and both setups (fixed line-scan, arm), the station's real
report goes through line_rules.decide; the action is compared with the case's truth:
    must_find (out of spec)   right = REWORK before the weld / REJECT after it; PASS = an ESCAPE
    in_spec, clean            right = PASS; REWORK / REJECT = a FALSE STOP; HOLD = time lost
    dont_care                 counted apart (sizes the detector is not asked to find)
Reported per setup and stage: right, escapes, false stops, holds; and the escapes that reach the weld
(out-of-spec modules passed at pre_busbar or pre_weld), the costly ones.

--credit data/decision/weld_counterfactual.json (analysis/weld_counterfactual.py: each pre-weld case
built on through the weld) prices the pre-weld decisions in welds: per setup, the bad seams (gap past
weld_gap_ok) that a REWORK kept from being welded, and the ones a PASS let through; the same for the
seams with lack_of_fusion or burn_through, which no sensor sees after the weld. Cases where a busbar
settled tipped against its carrier (> TIPPED_MRAD; 16 of 125 damaged cases, all busbar 0, sit at 72-85 mrad,
the rest <= 9 mrad) are counted apart, not credited: busbar 0's edge caught on the carrier tab with 0.05 mm
clearance (fixlist F2, a CAD fix in Fusion; first taken here for a settle artifact, corrected 29 Nov).
"""
import argparse
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

TIPPED_MRAD = 20.0     # busbar tilt beyond its carrier's: above this, busbar 0 is on F2's carrier tab

sys.path.insert(0, str(Path(__file__).resolve().parent))
import line_rules as R  # noqa: E402


def cases(root: Path):
    for tier in ('pod', 'clean'):
        for case in sorted((root / tier).glob('*/*/case.json')):
            yield tier, case.parent, json.loads(case.read_text())


def outcome(truth, stage, action):
    if truth == 'must_find':
        if action == R.PASS:
            return 'escape'
        return 'hold' if action == R.HOLD else 'right'
    if truth in ('in_spec', 'clean'):
        if action == R.PASS:
            return 'right'
        return 'hold' if action == R.HOLD else 'false_stop'
    return 'dont_care'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--dataset', type=Path, default=Path(__file__).resolve().parents[4] / 'MotoBat/data/dataset')
    ap.add_argument('--credit', type=Path, help='weld_counterfactual.json: price pre-weld decisions in seams')
    a = ap.parse_args()
    weld = json.loads(a.credit.read_text()) if a.credit else {}
    credit = defaultdict(Counter)
    tally = defaultdict(Counter)
    examples = defaultdict(list)
    for tier, folder, c in cases(a.dataset):
        for setup in ('fixed', 'arm'):
            f = folder / f'{setup}.report.json'
            if not f.exists():
                continue
            rep = json.loads(f.read_text())
            action, why = R.decide(rep, c['stage'])
            o = outcome(c['truth'], c['stage'], action)
            tally[(setup, c['stage'])][o] += 1
            tally[(setup, 'all')][o] += 1
            if o in ('escape', 'false_stop', 'hold') and len(examples[(setup, o)]) < 4:
                examples[(setup, o)].append(f'{c["family"]}/{c["name"]} ({c["truth"]}, {c.get("magnitude")}): {action} {why[:1]}')
            if o == 'escape' and c['stage'] in ('pre_busbar', 'pre_weld'):
                tally[(setup, 'all')]['escape_to_weld'] += 1
            w = weld.get(f'{tier}/{c["family"]}/{c["name"]}')
            if w and 'seams' in w:
                if max((w.get('busbar_tilt_mrad') or {'-': 0.0}).values()) > TIPPED_MRAD:
                    credit[setup]['tipped'] += 1
                    continue
                cr = credit[setup]
                stopped = action in (R.REWORK, R.HOLD)
                key = 'prevented' if stopped else 'welded'
                cr[f'{key}_seams'] += w['seams']
                cr[f'{key}_hidden'] += w['hidden_seams']
                cr[f'{key}_modules'] += w['seams'] > 0
                cr['modules'] += 1
                if stopped and w['seams'] == 0 and c['truth'] in ('in_spec', 'clean'):
                    cr['stopped_harmless'] += 1
                if not stopped and w['seams'] > 0 and len(examples[(setup, 'welded')]) < 6:
                    examples[(setup, 'welded')].append(f'{c["family"]}/{c["name"]} ({c["truth"]}): {w["seams"]} bad seams, '
                                                       f'{w["hidden_seams"]} hidden; {w["by_cls"]}')
    print(f'dataset: {a.dataset}')
    print('| setup | stage | right | escapes | false stops | holds | dont_care |')
    print('|---|---|---|---|---|---|---|')
    for (setup, stage), t in sorted(tally.items()):
        print(f'| {setup} | {stage} | {t["right"]} | {t["escape"]} | {t["false_stop"]} | {t["hold"]} | {t["dont_care"]} |')
    for setup in ('fixed', 'arm'):
        t = tally[(setup, 'all')]
        print(f'{setup}: escapes that reach the weld (out of spec, passed before it): {t["escape_to_weld"]}')
        if credit[setup]:
            cr = credit[setup]
            print(f'{setup}: welds, over {cr["modules"]} pre-weld modules: a stop (rework/hold) kept '
                  f'{cr["prevented_seams"]} bad seams ({cr["prevented_hidden"]} hidden) off {cr["prevented_modules"]} modules; '
                  f'a pass let {cr["welded_seams"]} through ({cr["welded_hidden"]} hidden) on {cr["welded_modules"]} modules; '
                  f'{cr["stopped_harmless"]} in-spec stops had no weld consequence; {cr["tipped"]} cases left out (busbar tipped > '
                  f'{TIPPED_MRAD:.0f} mrad: fixlist F2, the carrier tab)')
        for o in ('escape', 'false_stop', 'hold', 'welded'):
            for e in examples[(setup, o)]:
                print(f'   {o}: {e}')


if __name__ == '__main__':
    main()
