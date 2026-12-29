"""Do two machines give the same results? Compares every case that both dataset folders hold.

    python cloud/github/compare.py data/dataset_v4 data/dataset_v4g/s1

Reads the score files, so it can run while either dataset is still being built. Exits 1 if any
outcome, module decision, false-alarm count or measured value (beyond --tol) differs.
"""
import argparse
import json
import sys
from pathlib import Path

KEYS = ("outcome", "result", "false_alarms", "other")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("a", type=Path)
    ap.add_argument("b", type=Path)
    ap.add_argument("--tol", type=float, default=1e-6, help="allowed difference in the measured value")
    x = ap.parse_args()
    both = differ = 0
    worst = 0.0
    for fa in sorted(x.a.glob("*/*/*/*.score.json")):
        fb = x.b / fa.relative_to(x.a)
        if not fb.is_file():
            continue
        try:
            p, q = json.loads(fa.read_text()), json.loads(fb.read_text())
        except ValueError:              # being written right now
            continue
        if (p.get("plan") or {}).get("sha") != (q.get("plan") or {}).get("sha"):
            sys.exit(f"{fa.relative_to(x.a)}: scanned from different view plans, not comparable")
        both += 1
        why = [f"{k} {p.get(k)} vs {q.get(k)}" for k in KEYS if p.get(k) != q.get(k)]
        m, n = p.get("measured"), q.get("measured")
        if (m is None) != (n is None):
            why.append(f"measured {m} vs {n}")
        elif m is not None:
            worst = max(worst, abs(m - n))
            if abs(m - n) > x.tol:
                why.append(f"measured {m:.6f} vs {n:.6f}")
        if why:
            differ += 1
            print(f"{fa.relative_to(x.a)}: " + "; ".join(why))
    print(f"{both} cases in both, {differ} differ; largest difference in a measured value {worst:.2e}")
    return 1 if differ or not both else 0


if __name__ == "__main__":
    sys.exit(main())
