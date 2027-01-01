"""Does aiming the welds from S3b's report work on real detector output? (1 Jan 2027; ~10 s)

    ~/motobat/venv/bin/python analysis/weld_aim_check.py [dataset folder]

Takes every recorded pre-weld inspection whose true busbar positions are known (the 1.7 dataset's V6G run, in
the other worktree), feeds the detector's report to weld_aim.aim(), and measures how far each weld point ends
up from the true copper. Compared with welding at the taught points. Only the detector's error and the
module's pose at S3b are in here; what S4b adds on top is in analysis/error_budget.py.
"""
import json
import math
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/motobat_coordination/scripts'))
import weld_aim as A  # noqa: E402

DATA = Path.home() / 'projects/MotoBat/data/dataset_v6g_52917017173/s1'


def case(f):
    d = f.parent
    r, labels = json.loads(f.read_text()), json.loads((d / 'labels.json').read_text())
    if r['stage'] != 'pre_weld':
        return None
    fix = json.loads((d / f.name.replace('report', 'score')).read_text()).get('fixture') or {}
    t = fix.get('translation_mm', (0, 0, 0))
    module = (t[0], t[1], fix.get('yaw_deg', 0.0))
    bars = {b['index']: (b['centre'][0] - A.BARS[b['index']][0], b['centre'][1] - A.BARS[b['index']][1], b.get('yaw_deg', 0.0))
            for b in labels['busbars']}
    got, got_module = A.from_report(r)
    if A.usable(got, got_module):
        return d.name, None
    true = A.aim(bars, module)
    err = [np.subtract(got[i], bars[i]) for i in bars]
    return (d.name, max(math.hypot(b[0], b[1]) for b in bars.values()), A.worst_miss(A.aim(), true),
            A.worst_miss(A.aim(got, got_module), true), err, np.subtract(got_module, module))


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else DATA
    files = [f for f in sorted(root.glob('**/fixed+arm.report.json')) if (f.parent / 'labels.json').exists()]
    with ThreadPoolExecutor(8) as ex:
        rows = [r for r in ex.map(case, files) if r]
    refused = [r for r in rows if r[1] is None]
    rows = [r for r in rows if r[1] is not None]
    err, reg = np.concatenate([r[4] for r in rows]), np.array([r[5] for r in rows])
    print(f'{len(rows)} modules ({len(refused)} more refused: a busbar was not measured), {len(err)} busbars, {24 * len(rows)} welds')
    print('S3b against the truth, one sigma: busbar dx %.4f dy %.4f mm, yaw %.4f deg;  module dx %.4f dy %.4f mm, yaw %.4f deg'
          % (*err.std(0), *reg.std(0)))
    for name, sel in (('busbars within tolerance (0.20 mm)', lambda r: r[1] <= 0.2), ('busbars further off', lambda r: r[1] > 0.2)):
        s = [r for r in rows if sel(r)]
        if not s:
            continue
        taught, aimed = np.array([r[2] for r in s]), np.array([r[3] for r in s])
        print(f'{name}: {len(s)} modules, busbars up to {max(r[1] for r in s):.2f} mm off')
        for label, v in (('welding at the taught points', taught), ('aimed from the report', aimed)):
            print(f'   {label:30s} worst weld: along the line {v[:, 0].max():.3f} mm, across {v[:, 1].max():.3f} mm; '
                  f'median module {np.median(v[:, 0]):.3f} / {np.median(v[:, 1]):.3f}')


if __name__ == '__main__':
    main()
