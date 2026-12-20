"""Is 2.9's one-point-under plan (s1) as good as the plan that keeps v3's coverage (s0)?
(fixlist F11's acceptance test.)

    python -m defectgen.plan_accept --s1 data/dataset_v4 --s0 data/dataset_v4_s0 \\
        --plans1 data/plan29/s1/arm_fixed --plans0 data/plan29/s0/arm_fixed

Both folders hold the same cases (recipe, seed, fixture and noise are all fixed by the
recipe), scanned with the `fixed+arm` setup, one from each plan. Because the cases are
the same, the two plans are compared case by case, not as two independent samples.

s1 is accepted for a class when all three hold:

1. **Recall is not lower beyond noise.** Among the class's must-find cases that both plans
   looked at (neither `not_covered`), count b = cases s0 hit and s1 did not, and c = the
   reverse. Cases both hit or both missed say nothing about which plan is better. If the
   plans were equal, each of the b + c disagreeing cases would be equally likely to go
   either way, so b would be Binomial(b + c, 1/2). The one-sided p-value is the chance of b
   or more under that: P(X >= b). s1 fails when p < ALPHA. This is the exact McNemar test.
2. **Not-covered does not rise beyond the coverage given up.** s1 covers Δ less of the
   class's required area than s0 (area-weighted, from each plan's `patches.npz`, the same
   measure 2.9 planned to). A defect placed uniformly over the required area then falls in
   the lost part with chance Δ, so over N cases the extra `not_covered` count is about
   Binomial(N, Δ). s1 fails when its rise exceeds that distribution's 95th percentile.
   (Defects are not exactly uniform over the area; this is the stated approximation.)
3. **False alarms are not higher.** Findings on no label, summed over every case both
   plans ran, plus false rejects on in-spec and clean modules: s1's total must be no
   larger than s0's. No noise allowance: the null sweep's count is the gate.

Otherwise v4 uses s0.
"""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.stats import binom

from .dataset import read_index

ALPHA = 0.05
SETUP = "fixed+arm"
TIERS = ("pod", "clean", "grr")


def class_coverage(plans: Path, stage: str, cls: str, q: dict, setup: str = SETUP) -> float | None:
    """Area fraction of the class's required patches that `setup` covers in this plan."""
    f = Path(plans) / f"{stage}.patches.npz"
    if not f.is_file():
        return None
    z = np.load(f)
    fams = q["stages"].get(stage, {})
    rows = [i for i, name in enumerate(z["classes"]) if cls in fams.get(str(name), {}).get("members", [])]
    if not rows or setup not in z:
        return None
    req = z["required"][rows].any(axis=0)
    got = (z[setup][rows] & z["required"][rows]).any(axis=0)
    area = z["area"] if "area" in z else np.ones(len(req))
    total = float(area[req].sum())
    return float(area[got].sum()) / total if total else None


def mcnemar_one_sided(b: int, c: int) -> float:
    """P(X >= b), X ~ Binomial(b + c, 1/2): how often equal plans would split this badly
    against s1. 1.0 when the plans never disagree."""
    n = b + c
    return 1.0 if n == 0 else float(binom.sf(b - 1, n, 0.5))


def _rows(root: Path, setup: str) -> dict:
    out = {}
    for tier in TIERS:
        f = Path(root) / tier / "index.jsonl"
        if f.is_file():
            for key, r in read_index(f).items():
                if setup in r["setups"]:
                    out[(tier, *key)] = r
    return out


def compare(s1: Path, s0: Path, plans1: Path, plans0: Path, q: dict | None = None,
            setup: str = SETUP, families: dict | None = None) -> dict:
    """Per-class verdicts and the shared false-alarm gate, from two dataset folders."""
    if q is None:
        from .coverage import load_coverage_params
        q = load_coverage_params()
    if families is None:
        from .dataset import load_dataset_params
        families = load_dataset_params()["families"]
    a, b0 = _rows(s1, setup), _rows(s0, setup)
    both = sorted(set(a) & set(b0))
    per: dict = defaultdict(lambda: {"b": 0, "c": 0, "n": 0, "nc1": 0, "nc0": 0, "hit1": 0, "hit0": 0, "stage": None})
    fa = {"s1": 0, "s0": 0}
    for key in both:
        r1, r0 = a[key], b0[key]
        o1, o0 = r1["setups"][setup], r0["setups"][setup]
        fa["s1"] += o1.get("false_alarms", 0) + (o1["outcome"] == "false_reject")
        fa["s0"] += o0.get("false_alarms", 0) + (o0["outcome"] == "false_reject")
        if key[0] != "pod" or r1["truth"] != "must_find":
            continue
        p = per[r1["cls"]]
        p["stage"] = p["stage"] or families.get(r1["family"], {}).get("stage")
        p["n"] += 1
        p["nc1"] += o1["outcome"] == "not_covered"
        p["nc0"] += o0["outcome"] == "not_covered"
        if "not_covered" in (o1["outcome"], o0["outcome"]):
            continue
        h1, h0 = o1["outcome"] == "hit", o0["outcome"] == "hit"
        p["hit1"] += h1
        p["hit0"] += h0
        p["b"] += h0 and not h1
        p["c"] += h1 and not h0
    classes = {}
    for cls, p in sorted(per.items()):
        c1 = class_coverage(plans1, p["stage"], cls, q, setup) if p["stage"] else None
        c0 = class_coverage(plans0, p["stage"], cls, q, setup) if p["stage"] else None
        delta = max(0.0, c0 - c1) if c1 is not None and c0 is not None else 0.0
        allowed = int(binom.ppf(0.95, p["n"], delta)) if delta > 0 else 0
        pval = mcnemar_one_sided(p["b"], p["c"])
        rise = p["nc1"] - p["nc0"]
        classes[cls] = {**p, "p_recall": pval, "coverage_s1": c1, "coverage_s0": c0, "coverage_given_up": delta,
                        "not_covered_rise": rise, "not_covered_allowed": allowed,
                        "recall_ok": pval >= ALPHA, "coverage_ok": rise <= allowed}
        classes[cls]["ok"] = classes[cls]["recall_ok"] and classes[cls]["coverage_ok"]
    fa_ok = fa["s1"] <= fa["s0"]
    return {"setup": setup, "cases_compared": len(both), "only_in_s1": len(set(a) - set(b0)),
            "only_in_s0": len(set(b0) - set(a)), "false_alarms": fa, "false_alarms_ok": fa_ok,
            "classes": classes, "accept_s1": fa_ok and bool(classes) and all(c["ok"] for c in classes.values())}


def format_result(res: dict) -> str:
    out = [f"setup {res['setup']}: {res['cases_compared']} cases in both "
           f"(only in s1 {res['only_in_s1']}, only in s0 {res['only_in_s0']})",
           f"  {'class':18s} {'n':>4s} {'hit s1/s0':>10s} {'b':>3s} {'c':>3s} {'p':>6s} "
           f"{'cov s1/s0 %':>13s} {'n.c. rise':>9s} {'allowed':>7s}  verdict"]
    for cls, c in res["classes"].items():
        cov = (f"{100 * c['coverage_s1']:.1f}/{100 * c['coverage_s0']:.1f}"
               if c["coverage_s1"] is not None and c["coverage_s0"] is not None else "-")
        why = [] if c["ok"] else (["recall"] if not c["recall_ok"] else []) + (["not covered"] if not c["coverage_ok"] else [])
        out.append(f"  {cls:18s} {c['n']:4d} {c['hit1']:>4d}/{c['hit0']:<5d} {c['b']:3d} {c['c']:3d} "
                   f"{c['p_recall']:6.3f} {cov:>13s} {c['not_covered_rise']:9d} {c['not_covered_allowed']:7d}  "
                   f"{'ok' if c['ok'] else 'FAIL: ' + ', '.join(why)}")
    fa = res["false_alarms"]
    out.append(f"  false alarms + false rejects: s1 {fa['s1']}, s0 {fa['s0']}  "
               f"{'ok' if res['false_alarms_ok'] else 'FAIL'}")
    out.append("ACCEPT s1" if res["accept_s1"] else "REJECT s1: v4 uses s0")
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser(prog="python -m defectgen.plan_accept", description=__doc__.split("\n")[0])
    ap.add_argument("--s1", type=Path, required=True, help="dataset folder scanned with the s1 plan")
    ap.add_argument("--s0", type=Path, required=True, help="the same cases scanned with the s0 plan")
    ap.add_argument("--plans1", type=Path, default=Path("data/plan29/s1/arm_fixed"))
    ap.add_argument("--plans0", type=Path, default=Path("data/plan29/s0/arm_fixed"))
    ap.add_argument("--setup", default=SETUP)
    ap.add_argument("--json", type=Path, default=None, help="also write the result here")
    a = ap.parse_args()
    res = compare(a.s1, a.s0, a.plans1, a.plans0, setup=a.setup)
    print(format_result(res))
    if a.json:
        a.json.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
