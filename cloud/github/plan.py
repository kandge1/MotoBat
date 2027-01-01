"""Split dataset v7 into GitHub Actions jobs (.github/workflows/dataset.yml).

    python cloud/github/plan.py smoke|full|exam     # prints first=, rest= and known=<json>

A job is one `python -m defectgen.dataset ... --shard i/N`, so no case is ever run twice. It must
finish well inside GitHub's 6 h per job, and `rest` must stay under 256 jobs (one matrix).
"first" is what runs before anything else: the pilot cases (smoke), every clean module (full), or the exam.
"rest" starts only if the clean modules show no systematic false alarms (merge.py --gate).
"""
import json
import sys

# Only the s1 view plan: v4 compared it with s0 and accepted it (30 Dec 2026).
# out folder (= plan), setup, tier, extra arguments, number of jobs
SMOKE = [("s1", "fixed+arm", "pod", "--pilot", 10), ("s1", "fixed", "pod", "--pilot", 2)]
CLEAN = [("s1", "fixed+arm", "clean", "", 10), ("s1", "fixed", "clean", "", 2)]
REST = [("s1", "fixed+arm", "pod", "", 48), ("s1", "fixed+arm", "grr", "", 15), ("s1", "fixed", "pod", "", 12), ("s1", "fixed", "grr", "", 4)]

# The exam: 4,000 new modules, once, on a detector that no longer changes. 324 h of work by the times of 1 Jan 2027:
# 112 jobs of 2.8 to 3.0 h, 20.7 h on 16 machines, which all finish within 15 minutes of each other. Other numbers near it
# split the 20 defect families less evenly.
EXAM = [("s1", "fixed+arm", "exam", "", 112)]

# The known cases, in a smoke run: setup and number of jobs. One job on each of the 16 machines is quickest
# (~1 h for all 289 cases, from the times of 1 Jan 2027, with the 19 passes after welding): with more jobs, some
# start late and run on alone.
KNOWN = [("fixed", 2), ("arm", 10), ("fixed+arm", 4)]


def jobs(steps):
    return [{"id": f"{plan}-{setup.replace('+', '_')}-{tier}-{i:02d}", "plan": plan, "setup": setup, "tier": tier,
             "extra": extra, "shard": f"{i}/{n}"}
            for plan, setup, tier, extra, n in steps for i in range(n)]


if __name__ == "__main__":
    mode = sys.argv[1]
    first, rest = {"smoke": (jobs(SMOKE), []), "full": (jobs(CLEAN), jobs(REST)), "exam": (jobs(EXAM), [])}[mode]
    assert len(first) <= 256 and len(rest) <= 256
    print("first=" + json.dumps(first))
    print("rest=" + json.dumps(rest))
    print("known=" + json.dumps([{"id": f"{s.replace('+', '_')}-{i}", "setup": s, "shard": f"{i}/{n}"}
                                 for s, n in KNOWN for i in range(n)] if mode == "smoke" else []))
