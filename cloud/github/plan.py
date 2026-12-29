"""Split dataset v4 into GitHub Actions jobs (.github/workflows/dataset.yml).

    python cloud/github/plan.py smoke|full     # prints first=<json> and rest=<json>

A job is one `python -m defectgen.dataset ... --shard i/N`, so no case is ever run twice. It must
finish well inside GitHub's 6 h per job, and `rest` must stay under 256 jobs (one matrix).
"first" is what runs before anything else: the pilot cases (smoke), or every clean module (full).
"rest" starts only if the clean modules show no systematic false alarms (merge.py --gate).
"""
import json
import sys

# The classes s1 gave coverage up on: the ones the s0 comparison needs (data/chain_v4.sh).
SUBSET = ("fod handling_damage carrier_seating spatter missing_weld short_weld seam_deviation "
          "width_deviation reinforcement weld_path_drift weld_arc")
# out folder (= plan), setup, tier, extra arguments, number of jobs
SMOKE = [("s1", "fixed+arm", "pod", "--pilot", 10), ("s1", "fixed", "pod", "--pilot", 2)]
CLEAN = [("s1", "fixed+arm", "clean", "", 10), ("s0", "fixed+arm", "clean", "", 10), ("s1", "fixed", "clean", "", 2)]
REST = [("s1", "fixed+arm", "pod", "", 48), ("s0", "fixed+arm", "pod", f"--family {SUBSET}", 30),
        ("s1", "fixed+arm", "grr", "", 15), ("s1", "fixed", "pod", "", 12), ("s1", "fixed", "grr", "", 4)]


def jobs(steps):
    return [{"id": f"{plan}-{setup.replace('+', '_')}-{tier}-{i:02d}", "plan": plan, "setup": setup, "tier": tier,
             "extra": extra, "shard": f"{i}/{n}"}
            for plan, setup, tier, extra, n in steps for i in range(n)]


if __name__ == "__main__":
    mode = sys.argv[1]
    first, rest = (jobs(SMOKE), []) if mode == "smoke" else (jobs(CLEAN), jobs(REST))
    assert len(first) <= 256 and len(rest) <= 256
    print("first=" + json.dumps(first))
    print("rest=" + json.dumps(rest))
