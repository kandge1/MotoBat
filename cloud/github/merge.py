"""Put the jobs' results together (.github/workflows/dataset.yml).

    python cloud/github/merge.py PARTS OUT --mode smoke|full|exam [--gate]

PARTS holds one folder per job, each with s1/ or s0/ in the dataset layout. OUT gets one s1/ and one
s0/ with every case and a joined <tier>/index.jsonl. Exits 1 if a planned case has no result.
--gate looks at the clean modules only, and exits 1 if false alarms look systematic (same rule as
data/tripwire.py: 10 regions in one module, or more than max(3, 2 %) of the modules with any).
"""
import argparse
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plan import CLEAN, EXAM, REST, SMOKE

from defectgen.dataset import clean_cases, exam_cases, grr_cases, load_dataset_params, pod_cases, read_index
from defectgen.detect import load_detect_params


def planned(steps) -> set:
    """Every (plan, setup, tier, family, name) these steps should give."""
    q, dp = load_dataset_params(), load_detect_params()
    out = set()
    for plan, setup, tier, extra, _ in steps:
        words = extra.split()
        if tier == "pod":
            cases = pod_cases(q, dp, words[1:] if words[:1] == ["--family"] else None)
            if words == ["--pilot"]:        # as dataset.py: each family's largest size
                fams = list(dict.fromkeys(c.family for c in cases))
                cases = [max((c for c in cases if c.family == f), key=lambda c: (c.magnitude, -len(c.name)))
                         for f in fams]
        else:
            cases = {"clean": lambda: clean_cases(q), "grr": lambda: grr_cases(q, dp),
                     "exam": lambda: exam_cases(q, dp)}[tier]()
        out |= {(plan, setup, tier, c.family, c.name) for c in cases}
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("parts", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--mode", choices=["smoke", "full", "exam"], required=True)
    ap.add_argument("--gate", action="store_true")
    a = ap.parse_args()
    for part in sorted(p for p in a.parts.iterdir() if p.is_dir()):
        for plan in ("s1", "s0"):
            for f in sorted((part / plan).rglob("*")) if (part / plan).is_dir() else []:
                to = a.out / plan / f.relative_to(part / plan)
                if f.is_dir() or "_spill" in f.parts:
                    continue
                to.parent.mkdir(parents=True, exist_ok=True)
                if f.name == "index.jsonl":
                    with open(to, "a") as fh:
                        fh.write(f.read_text())
                else:
                    shutil.copy2(f, to)
    steps = {"smoke": SMOKE, "full": CLEAN if a.gate else CLEAN + REST, "exam": EXAM}[a.mode]
    got = {}
    for f in sorted(a.out.glob("s?/*/index.jsonl")):
        plan, tier = f.parts[-3], f.parts[-2]
        for (fam, name), row in read_index(f).items():
            for setup, v in row["setups"].items():
                got[(plan, setup, tier, fam, name)] = v
    want = planned(steps)
    missing = sorted(want - got.keys())
    bad = False
    print("| plan | setup | tier | cases | modules with false alarms | worst | mean s per case |\n|---|---|---|---|---|---|---|")
    for key in sorted({k[:3] for k in want}):
        rows = {k: v for k, v in got.items() if k[:3] == key}
        fa = [v.get("false_alarms") or 0 for v in rows.values()]
        n, some, worst = len(rows), sum(x > 0 for x in fa), max(fa, default=0)
        secs = [v["seconds"] for v in rows.values() if v.get("seconds")]
        print(f"| {' | '.join(key)} | {n} / {sum(k[:3] == key for k in want)} | {some} | {worst} | "
              f"{sum(secs) / max(1, len(secs)):.0f} |")
        bad |= worst >= 10 or some > max(3, 0.02 * n)
    print()
    for k in missing[:20]:
        print(f"- MISSING {' '.join(k)}")
    print(f"\n{len(want) - len(missing)} of {len(want)} planned results" + (", INCOMPLETE" if missing else ", complete"))
    if a.gate and bad:
        print("\nSTOPPED: false alarms on clean modules look systematic")
    return 1 if missing or (a.gate and bad) else 0


if __name__ == "__main__":
    sys.exit(main())
