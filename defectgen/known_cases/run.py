"""Run the known cases (cases.yaml) through the current detector and say, per
case, whether it did at least as well as accepted. Run from the repo root,
memory-capped like any heavy job:

    systemd-run --user --scope -q -p MemoryMax=14G -p MemorySwapMax=0 \\
        python defectgen/known_cases/run.py [--setup fixed|arm|fixed+arm] [--src F7 ...] [--root DIR]

Exit status 0 only if every selected case passes. Results go under
data/known_cases_runs/<date_time>/ (or --root); rerunning with the same --root
resumes, reusing finished cases. A full run: fixed ~30 min, arm ~3 h.
"""
import argparse
import gc
import hashlib
import os
import json
import sys
import time
from pathlib import Path

import yaml

from defectgen.dataset import Runner, clean_cases, exam_cases, grr_cases, load_dataset_params, pod_cases
from defectgen.detect import load_detect_params

HERE = Path(__file__).resolve().parent
CODE = HERE.parent / "src" / "defectgen"
MARK = Path("data/known_cases_runs/LAST_PASS.json")


def code_hash(accepted: bool = True) -> str:
    """Fingerprint of everything that decides a pass: the package's code and
    configs, the module meshes, and this list. Any edit, a Fusion re-export
    included, means the known cases must pass again. Without `accepted`, only what
    decides a result: editing the accepted values changes the verdict, not what
    the detector found, so finished results can be judged again (--judge-only)."""
    from defectgen.parts import mesh_dir
    h = hashlib.sha256()
    files = sorted(p for p in CODE.rglob("*") if p.suffix in (".py", ".yaml") and "__pycache__" not in p.parts)
    for f in files + ([HERE / "cases.yaml"] if accepted else []):
        h.update(str(f.relative_to(HERE.parent)).encode())
        h.update(f.read_bytes())
    for f in sorted(mesh_dir().glob("*.stl")):   # by name: the mesh folder is outside the package
        h.update(f"meshes/{f.name}".encode())
        h.update(f.read_bytes())
    return h.hexdigest()[:16]
SETUPS = ("fixed", "arm", "fixed+arm")
# `arm` flies 1.5's plan (dataset.PLANS); `fixed+arm` the accepted gap-filling plan (task 2.9, s1).
PLAN_OF = {"fixed+arm": "data/plan29/s1/arm_fixed"}
STAGES = ["pre_busbar", "pre_weld", "post_weld"]
RANK = {"must_find": {"hit": 3, "partial": 2, "miss": 1, "not_covered": 1},
        "in_spec": {"pass": 2, "false_reject": 1}}


def slug(name: str) -> str:
    """A case name as a folder name (regress tags have spaces, '+', '>')."""
    return "".join(ch if ch.isalnum() or ch in "._-" else "_" for ch in name)


class RegressCase:
    """A case of a defectgen.regress group, run through one dataset setup and
    scored by its TP / FN / FP counts (evaluate.py), stored like a dataset case."""
    tier = "regress"

    def __init__(self, group, tag, stage, defects, kw):
        self.family, self.name, self.stage, self.defects, self.kw = group, tag, stage, defects, kw

    def run(self, setup: str, out: Path) -> dict:
        from defectgen import regress as R
        rep, ev, td = R.run(self.stage, self.defects, ["line_scan"], setup=setup, **self.kw)
        tot = ev["total"]
        got = {"outcome": "regress", "tp": tot["tp"], "fn": tot["fn"], "false_alarms": tot["fp"],
               "other": tot["other"], "measured": None, "seconds": round(td, 1),
               "findings": [{"verdict": v, "cls": f.cls, "magnitude": f.magnitude, "location": list(f.location),
                             "capture": f.capture, "feature": f.feature}
                            for f, v in zip(rep.findings, ev["finding_verdicts"])]}
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(got, indent=1, default=float))
        return got


def memory_capped() -> bool:
    """Is this process inside a cgroup with a memory limit (systemd-run -p
    MemoryMax=...)? Computing a case uncapped can take the laptop down."""
    try:
        path = next(l.split("::", 1)[1].strip() for l in Path("/proc/self/cgroup").read_text().splitlines()
                    if l.startswith("0::"))
    except (OSError, StopIteration):
        return False
    d = Path("/sys/fs/cgroup") / path.lstrip("/")
    while d != Path("/sys/fs/cgroup") and d != d.parent:
        f = d / "memory.max"
        if f.is_file() and f.read_text().strip() != "max":
            return True
        d = d.parent
    return False


def judge(want: dict, got: dict, meas_tol: float) -> tuple[str, list[str]]:
    """PASS / BETTER / FAIL, and the reasons. The scale comes from the accepted
    outcome itself: a recipe's truth is only filled in while it runs, so a
    reused result has none (a first version ranked by it and passed a miss
    against an accepted partial)."""
    why, better = [], False
    if "tp_max" in want:                # under tolerance: finding it is a false reject
        if got["tp"] > want["tp_max"]:
            why.append(f"flagged an in-spec part: TP {got['tp']} > {want['tp_max']}")
    elif "tp" in want:                  # a regress case: counts, not an outcome
        if got["tp"] < want["tp"]:
            why.append(f"found {got['tp']} < accepted {want['tp']}")
        if got["fn"] > want["fn"]:
            why.append(f"missed {got['fn']} > accepted {want['fn']}")
        better |= got["tp"] > want["tp"] or got["fn"] < want["fn"]
    rank = next((t for t in RANK.values() if want.get("outcome") in t), None)
    if rank is not None:
        if got["outcome"] not in rank:
            why.append(f"outcome {got['outcome']} is not on the scale of accepted {want['outcome']}")
        else:
            g, w = rank[got["outcome"]], rank[want["outcome"]]
            if g < w:
                why.append(f"outcome {got['outcome']} < accepted {want['outcome']}")
            better |= g > w
    fa = got["false_alarms"] or 0
    if fa > want["fa"]:
        why.append(f"false alarms {fa} > accepted {want['fa']}")
    better |= fa < want["fa"]
    if "other" in want:                 # wrong-class findings, where a case pins them (F10h)
        oth = got.get("other") or 0
        if oth > want["other"]:
            why.append(f"wrong-class findings {oth} > accepted {want['other']}")
        better |= oth < want["other"]
    warn = []
    m, wm = got.get("measured"), want.get("meas")
    if m is not None and wm is not None and abs(m - wm) > meas_tol:
        warn.append(f"meas {m:.4f} vs accepted {wm:.4f}")
    return ("FAIL" if why else "BETTER" if better else "PASS"), why + warn


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--setup", choices=SETUPS, default=None, help="only this setup")
    ap.add_argument("--shard", default=None, metavar="i/N",
                    help="only every Nth selected case from the ith (cloud/github): judge the joined parts with --judge-only")
    ap.add_argument("--src", nargs="+", default=None, help="only cases tagged with one of these (F7, targeted, ...)")
    ap.add_argument("--root", default=None, help="results folder (default data/known_cases_runs/<now>); reuse to resume")
    ap.add_argument("--list", action="store_true", help="print the selected cases and exit")
    ap.add_argument("--judge-only", action="store_true",
                    help="judge the results already in --root; never compute (a missing case is MISSING)")
    ap.add_argument("--uncapped", action="store_true",
                    help="allow computing without a memory cap (not on the laptop: one case can take 14 GB)")
    ap.add_argument("--check", action="store_true",
                    help="exit 0 only if a full pass is recorded for the code as it is now (no run)")
    args = ap.parse_args()
    if args.check:
        mark = json.loads(MARK.read_text()) if MARK.is_file() else {}
        now = code_hash()
        if mark.get("code") == now:
            print(f"known cases passed for this code ({now}) at {mark['when']} in {mark['root']}")
            return 0
        print(f"no full known-cases pass for this code ({now}); last pass: {mark.get('code', 'none')}. "
              f"Run: python defectgen/known_cases/run.py")
        return 1

    spec = yaml.safe_load((HERE / "cases.yaml").read_text())
    want = [c for c in spec["cases"]
            if (args.setup is None or c["setup"] == args.setup)
            and (args.src is None or set(c["src"]) & set(args.src))]
    if args.shard:
        i, n = map(int, args.shard.split("/"))
        want.sort(key=lambda c: (c["setup"], c["tier"], c["family"], c["name"]))
        want = want[i::n]
    if args.list:
        for c in want:
            print(c["setup"], c["tier"], c["family"], c["name"], c.get("outcome", f"TP>={c.get('tp')} FN<={c.get('fn')}"),
                  "fa<=", c["fa"], c["src"])
        print(len(want), "cases")
        return 0

    code_at_start, made_by = code_hash(), code_hash(accepted=False)
    q, dp = load_dataset_params(), load_detect_params()
    recipes = {"pod": pod_cases(q, dp), "grr": grr_cases(q, dp), "clean": clean_cases(q),
               "practice": exam_cases(q, dp, "practice")}
    index = {(t, r.family, r.name): r for t, rs in recipes.items() for r in rs}
    from defectgen import regress as R
    for group in {c["family"] for c in want if c["tier"] == "regress"}:
        for tag, st, d, kw in R.group_cases(group):
            index[("regress", group, tag)] = RegressCase(group, tag, st, d, kw)
    missing = [c for c in want if (c["tier"], c["family"], c["name"]) not in index]
    if missing:
        sys.exit(f"cases.yaml names cases the dataset no longer has: {missing}")

    root = Path(args.root or f"data/known_cases_runs/{time.strftime('%Y%m%d_%H%M')}")
    root.mkdir(parents=True, exist_ok=True)
    # Results reused from --root must come from this code. A folder that does not
    # say (e.g. data/probes/run_case.py output) is taken on trust and stamped now.
    stamp = root / "CODE"
    if stamp.is_file() and stamp.read_text().strip() != made_by:
        sys.exit(f"{root} holds results from other code ({stamp.read_text().strip()} vs {made_by}); "
                 f"use a new --root")
    if not args.judge_only:
        stamp.write_text(made_by + "\n")
    print(f"{len(want)} known cases -> {root}" + ("  (judge only)" if args.judge_only else ""), flush=True)
    tally = {"PASS": 0, "BETTER": 0, "FAIL": 0, "MISSING": 0}
    fails = []
    with open(os.devnull if args.judge_only else root / "results.jsonl", "a") as log:
        for setup in SETUPS:
            mine = [c for c in want if c["setup"] == setup]
            if not mine:
                continue
            run = None                  # built on the first case that needs computing
            # Dataset cases, then regress cases (each harness holds its own
            # references: never both at once), each one stage's reference at a
            # time: three at once OOM-killed a 7 GB cap (13 Nov 2026).
            mine.sort(key=lambda c: (c["tier"] == "regress",
                                     STAGES.index(index[(c["tier"], c["family"], c["name"])].stage)))
            for c in mine:
                r = index[(c["tier"], c["family"], c["name"])]
                t = time.time()
                f = root / r.tier / r.family / slug(r.name) / f"{setup}.score.json"
                if f.is_file():
                    got = json.loads(f.read_text())
                elif args.judge_only:
                    tally["MISSING"] += 1
                    print(f"MISSING {setup:5s} {r.tier:5s} {r.family:16s} {r.name:24s}", flush=True)
                    continue
                else:
                    if run is None and not args.uncapped and not memory_capped():
                        sys.exit("refusing to compute a case without a memory cap: run under\n"
                                 "  systemd-run --user --scope -q -p MemoryMax=14G -p MemorySwapMax=0 ...\n"
                                 "or pass --judge-only to judge existing results")
                    if r.tier == "regress":
                        if run is not None:
                            run = None
                            gc.collect()
                        got = r.run(setup, f)
                    else:
                        run = run or Runner(q, [setup], root, PLAN_OF.get(setup))
                        if r.stage not in run._refs:
                            run._refs.clear()
                            gc.collect()
                        got = run.run(r)["setups"][setup]
                verdict, why = judge(c, got, spec["meas_tol"])
                tally[verdict] += 1
                shown = got["outcome"] if r.tier != "regress" else f"TP {got['tp']} FN {got['fn']}"
                line = (f"{verdict:6s} {setup:5s} {r.tier:7s} {r.family:16s} {r.name[:44]:44s} {shown:12s} "
                        f"fa {got['false_alarms']}  [{','.join(c['src'])}]  ({time.time() - t:.0f} s)")
                if why:
                    line += "  " + "; ".join(why)
                print(line, flush=True)
                if verdict == "FAIL":
                    fails.append(line)
                log.write(json.dumps({"setup": setup, "tier": r.tier, "family": r.family, "name": r.name,
                                      "verdict": verdict, "why": why, "outcome": got["outcome"],
                                      "false_alarms": got["false_alarms"], "measured": got.get("measured")}) + "\n")
                log.flush()
    print(f"\n{tally['PASS']} pass, {tally['BETTER']} better, {tally['FAIL']} FAIL"
          + (f", {tally['MISSING']} MISSING" if tally["MISSING"] else "") + f" of {len(want)}")
    for line in fails:
        print("  " + line)
    trusted = stamp.is_file() and stamp.read_text().strip() == made_by
    if not fails and not tally["MISSING"] and args.setup is None and args.src is None and not args.shard:
        if not trusted:
            print(f"{root} is not stamped with this code (computed elsewhere): no pass recorded")
            return 1
        if code_hash() != code_at_start:
            print("the code changed during this run: no pass recorded; run again")
            return 1
        MARK.parent.mkdir(parents=True, exist_ok=True)
        MARK.write_text(json.dumps({"code": code_at_start, "when": time.strftime("%Y-%m-%d %H:%M"),
                                    "root": str(root), "cases": len(want)}, indent=1))
        print(f"full pass recorded: {MARK}")
    if tally["BETTER"]:
        print("BETTER: review, then raise the accepted value in defectgen/known_cases/cases.yaml by hand.")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
