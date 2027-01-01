"""Rerun chosen cases on GitHub with a detector change that is not committed yet ("Pre-V7G Checks",
.github/workflows/checks.yml).

    python cloud/github/checks.py start LABEL LIST [--dry] [--known]   # here: LIST has one "<setup> <tier>/<family>/<name>" per line
    python cloud/github/checks.py get [RUN_ID]               # here: -> data/checks_<run id>/{fixed,fixed_arm,arm}/
    python cloud/github/checks.py run I/N                    # on GitHub: the I-th of N shares, into out/

`start` sends the difference between the files here and `main` on GitHub, under defectgen/, in this
script and in the arm's plans, with the run. The practice exam's modules can be run too, the exam's cannot (see exam_cases).
Anyone can read it there, like everything else in a public repository.
`--known` runs every known case too (defectgen/known_cases), and `get` judges them.
A check is for trying things out. It never stands in for the smoke run, which tests what was committed.
"""
import argparse
import base64
import gzip
import json
import math
import os
import subprocess
import sys
from pathlib import Path

MACHINES = 16                                               # as max-parallel in the workflows
SECONDS = {"fixed": 33, "fixed+arm": 280, "arm": 280}       # mean per case; fixed+arm after welding takes 570 (F32)
LONGEST = 9000                                              # seconds of work in one job at most: some take 1.3 x as long
                                                            # as these means say, and GitHub stops a job after 5 h
TESTS = 840                                                 # seconds to allow for defectgen's tests, on machine 0
KNOWN = {"fixed": 2, "fixed+arm": 4, "arm": 10}              # shares of the known cases, as in a smoke run (plan.py)
SENT = ["defectgen", "cloud/github/checks.py",      # and the arm plans, without their coverage maps (1 MB each):
        ":(glob)cloud/github/plans/**/*.plan.json"]     # those only sort missed defects into seen and not seen
PLANS = {"fixed": "data/plan29/s1/arm_fixed", "fixed+arm": "data/plan29/s1/arm_fixed", "arm": None}   # None: 1.5's


def pack(text: str) -> str:
    return base64.b64encode(gzip.compress(text.encode(), 9, mtime=0)).decode()


def unpack(text: str) -> str:
    return gzip.decompress(base64.b64decode(text)).decode()


def read(text: str) -> list[tuple]:
    """[(setup, tier, family, name)], each once, in the order given."""
    rows = [line.split() for line in text.splitlines() if line.strip()]
    for r in rows:
        if len(r) != 2 or r[0] not in (*SECONDS, "known") or r[1].count("/") != 2:
            sys.exit(f"not '<setup> <tier>/<family>/<name>': {' '.join(r)}")
    return list(dict.fromkeys((s, *c.split("/")) for s, c in rows))


def cost(c: tuple) -> float:
    """Seconds this case takes, or this share of the known cases: ("known", setup, share, shares)."""
    if c[0] != "known":
        return SECONDS[c[0]]
    listed = Path("defectgen/known_cases/cases.yaml").read_text().count(f'setup: "{c[1]}"')
    return listed * SECONDS[c[1]] / int(c[3])


def shares(cases: list[tuple], n: int) -> list[list[tuple]]:
    """Split over n machines, longest cases first, each to the machine with the least to do."""
    out, load = [[] for _ in range(n)], [TESTS] + [0] * (n - 1)
    for c in sorted(cases, key=lambda c: (-cost(c), c)):
        i = load.index(min(load))
        out[i].append(c)
        load[i] += cost(c)
    return out


def sh(*cmd: str) -> str:
    return subprocess.run(cmd, check=True, capture_output=True, text=True).stdout


def start(label: str, cases: list[tuple], dry: bool, known: bool = False) -> None:
    if known:
        cases = [("known", s, str(i), str(n)) for s, n in KNOWN.items() for i in range(n)] + cases
    sh("git", "fetch", "-q", "origin", "main")
    new = sh("git", "ls-files", "--others", "--exclude-standard", "defectgen/src")
    if new:
        sys.exit(f"git does not know these files, so they would not be sent (git add -N them first):\n{new}")
    patch = sh("git", "diff", "--binary", "origin/main", "--", *SENT)
    rounds = math.ceil((sum(map(cost, cases)) + TESTS) / MACHINES / LONGEST)
    n = min(MACHINES * rounds, len(cases))                   # a long list is cut into more jobs than machines
    longest = max(sum(cost(c) for c in s) + TESTS * (i == 0) for i, s in enumerate(shares(cases, n)))
    inputs = {"label": label, "patch": pack(patch) if patch else "", "jobs": json.dumps(list(range(n))),
              "cases": pack("\n".join(f"{c[0]} {'/'.join(c[1:])}" for c in cases))}
    size = len(json.dumps(inputs))
    print(sh("git", "diff", "--stat", "origin/main", "--", *SENT) or "no change against main")
    print(f"{len(cases)} cases in {n} jobs, {MACHINES} at a time, about {rounds * (longest / 60 + 4):.0f} min; "
          f"{size} of 65535 characters")
    if size > 65000:
        sys.exit("too large for one run: commit and push part of it first")
    if dry:
        return
    subprocess.run(["gh", "workflow", "run", "checks.yml", "--ref", "main", "--json"], input=json.dumps(inputs),
                   text=True, check=True)


def run(share: str) -> int:
    """The cases of one machine, from $CASES, and on the first one defectgen's tests. A case that
    breaks is reported at the end; the rest still run."""
    from defectgen.dataset import Runner, clean_cases, exam_cases, grr_cases, load_dataset_params, pod_cases
    from defectgen.detect import load_detect_params
    i, n = map(int, share.split("/"))
    q, dp = load_dataset_params(), load_detect_params()
    recipes = {(r.tier, r.family, r.name): r for r in pod_cases(q, dp) + clean_cases(q) + grr_cases(q, dp)
               + exam_cases(q, dp, "practice")}
    cases = read(unpack(os.environ["CASES"]))
    unknown = [c for c in cases if c[0] != "known" and c[1:] not in recipes]
    if unknown:
        sys.exit(f"the dataset has no such cases: {unknown}")
    runners, broken = {}, []
    for c in shares(cases, n)[i]:
        setup = c[0]
        if setup == "known":         # judged once all shares are together (`get`)
            if subprocess.run([sys.executable, "defectgen/known_cases/run.py", "--setup", c[1], "--shard", f"{c[2]}/{c[3]}",
                               "--uncapped", "--root", "out/known"]).returncode:
                broken.append(c)
                print("::error::" + " ".join(c), "a known case failed or broke", flush=True)
            continue
        if setup not in runners:
            runners[setup] = Runner(setups=[setup], root=Path("out") / setup.replace("+", "_"), plans=PLANS[setup])
        try:
            runners[setup].run(recipes[c[1:]])
            print("done", *c, flush=True)
        except Exception as e:
            broken.append(c)
            print("::error::" + " ".join(c), repr(e), flush=True)
    # The tests come last: a failing one must not cost the cases.
    tests = subprocess.run([sys.executable, "-m", "pytest", "-q", "tests"], cwd="defectgen").returncode if i == 0 else 0
    if tests:
        print("::error::defectgen's tests failed", flush=True)
    return 1 if broken or tests else 0


def get(run_id: str | None) -> None:
    run_id = run_id or sh("gh", "run", "list", "--workflow", "checks.yml", "--limit", "1", "--json", "databaseId",
                          "--jq", ".[0].databaseId").strip()
    to = Path(f"data/checks_{run_id}")
    if to.exists():
        sys.exit(f"{to} exists already")
    parts = to / "parts"
    subprocess.run(["gh", "run", "download", run_id, "--pattern", "check-*", "--dir", str(parts)], check=True)
    for f in sorted(p for p in parts.rglob("*") if p.is_file()):
        dest = to / Path(*f.relative_to(parts).parts[1:])
        dest.parent.mkdir(parents=True, exist_ok=True)
        if f.name == "index.jsonl" and dest.exists():
            dest.write_text(dest.read_text() + f.read_text())
            f.unlink()
        else:
            f.rename(dest)
    for d in sorted((p for p in parts.rglob("*") if p.is_dir()), reverse=True):
        d.rmdir()
    parts.rmdir()
    print(f"{sum(1 for _ in to.rglob('*.score.json'))} cases -> {to}")
    if (to / "known").is_dir():
        subprocess.run([sys.executable, "defectgen/known_cases/run.py", "--judge-only", "--root", str(to / "known")],
                       env={**os.environ, "PYTHONPATH": "defectgen/src"})


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="do", required=True)
    s = sub.add_parser("start")
    s.add_argument("label")
    s.add_argument("list", type=Path)
    s.add_argument("--dry", action="store_true", help="show what would be sent, and stop")
    s.add_argument("--known", action="store_true", help="every known case too")
    sub.add_parser("run").add_argument("share", metavar="I/N")
    sub.add_parser("get").add_argument("run_id", nargs="?")
    a = ap.parse_args()
    if a.do == "start":
        start(a.label, read(a.list.read_text()), a.dry, a.known)
    elif a.do == "get":
        get(a.run_id)
    else:
        sys.exit(run(a.share))
