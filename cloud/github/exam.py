"""The exam's result (V7GEXAM): new modules, judged once by a detector that no longer changes.

    python cloud/github/exam.py DATASET [--tier exam]     # DATASET holds <tier>/<family>/<name>/

Counts modules first: a bad one that is not rejected is an escape, whatever the reason, and a good one
that is not passed is a false reject. Then defects: every one past its limit, a module's second one too,
was found, missed in view, or missed where the scans do not look (coverage map, or listed by the report
itself as not measured). The map's patches are larger than a weld drop, so a missed drop it calls "in
view" can still lie in a shadow: each miss is listed with its place, to be checked ray by ray.
Intervals are exact (Clopper-Pearson), one-sided 95 %. Exits 1 if the pass mark is not met.
"""
import argparse
import collections
import json
import sys
from pathlib import Path

from scipy.stats import beta

from defectgen.dataset import SetupCoverage, exam_cases, load_dataset_params, unmeasured
from defectgen.detect import load_detect_params
from defectgen.evaluate import evaluate

ESCAPES, FALSE_REJECTS = 0, 5           # the pass mark, set by the user on 31 Dec 2026, for 3,000 bad and 1,000 good
SETUP = "fixed+arm"
FAMILIES = load_dataset_params()["families"]


def upper(k: int, n: int) -> float:
    """The rate that k of n rules out, at 95 % confidence: the true one is at most this."""
    return 1.0 if k >= n else float(beta.ppf(0.95, k + 1, n - k))


def read(folder: Path, cover: SetupCoverage) -> dict:
    """One module: its verdict, and what became of each of its defects past the limit."""
    case, rep, labels = (json.loads((folder / f).read_text()) for f in ("case.json", f"{SETUP}.report.json", "labels.json"))
    past = {case["cls"]} if case["truth"] == "must_find" else set()
    past |= {FAMILIES[x["family"]]["cls"] for x in case["params"].get("also", []) if x["truth"] == "must_find"}
    ev = evaluate(rep, labels)
    defects = []
    for d in ev["labels"]:
        if d["cls"] in past:
            looked = not unmeasured(rep, labels, d) and cover.seen(case["stage"], SETUP, d["cls"], d["bounds"]) is not False
            defects.append({"cls": d["cls"], "at": [round(float(v), 2) for v in d["location"]], "magnitude": round(d["magnitude"] or 0, 3),
                            "what": "found" if d["verdict"] == "tp" else "missed in view" if looked else "missed, not looked at"})
    return {"name": case["name"], "family": case["family"], "stage": case["stage"], "size": case["magnitude"],
            "bad": bool(past), "good": case["truth"] == "clean", "result": rep["result"], "defects": defects,
            "false_alarms": sum(v == "fp" for v in ev["finding_verdicts"]),
            "findings": [(f["cls"], round(f["magnitude"], 3), [round(v, 1) for v in f["location"]]) for f in rep["findings"]]}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dataset", type=Path)
    ap.add_argument("--tier", choices=["exam", "practice"], default="exam")
    a = ap.parse_args()
    cover = SetupCoverage("data/plan29/s1/arm_fixed")
    mods = [read(f.parent, cover) for f in sorted((a.dataset / a.tier).glob(f"*/*/{SETUP}.score.json"))]
    planned = {(r.family, r.name) for r in exam_cases(load_dataset_params(), load_detect_params(), a.tier)}
    missing = planned - {(m["family"], m["name"]) for m in mods}
    bad, good = [m for m in mods if m["bad"]], [m for m in mods if m["good"]]
    escapes, rejects = [m for m in bad if m["result"] == "OK"], [m for m in good if m["result"] != "OK"]
    defects = [(m, d) for m in bad for d in m["defects"]]
    count = collections.Counter(d["what"] for _, d in defects)

    print(f"# {'V7GEXAM' if a.tier == 'exam' else 'Practice exam'}: {len(mods)} of {len(planned)} modules\n")
    print("| | Result | True rate, 95 % sure | Pass mark |\n|---|---|---|---|")
    print(f"| Bad modules let through | {len(escapes)} of {len(bad)} | at most {100 * upper(len(escapes), len(bad)):.2f} % | {ESCAPES} |")
    print(f"| Good modules rejected | {len(rejects)} of {len(good)} | at most {100 * upper(len(rejects), len(good)):.2f} % | {FALSE_REJECTS} |")
    print(f"| Modules with a false alarm | {sum(m['false_alarms'] > 0 for m in mods)} of {len(mods)} | | |")
    print(f"| Defects found and named right | {count['found']} of {len(defects)} | | |")
    print(f"| Defects missed in view | {count['missed in view']} | | |")
    print(f"| Defects missed where no scan looks | {count['missed, not looked at']} | | |")

    print("\n| Defect | Bad modules | Let through | Of this defect: found | Missed |\n|---|---|---|---|---|")
    for fam in sorted({m["family"] for m in bad}):
        ms = [m for m in bad if m["family"] == fam]
        ds = [d for _, d in defects if d["cls"] == FAMILIES[fam]["cls"]]
        print(f"| {fam} | {len(ms)} | {sum(m['result'] == 'OK' for m in ms)} | {sum(d['what'] == 'found' for d in ds)} of {len(ds)} | "
              f"{sum(d['what'] != 'found' for d in ds)} |")

    def show(title, rows):
        print(f"\n## {title}: {len(rows)}\n")
        for r in rows:
            print(f"- {r}")
    show("Bad modules let through", [f"{m['family']}/{m['name']} ({m['stage']}): " + "; ".join(
        f"{d['cls']} {d['magnitude']} at {d['at']}, {d['what']}" for d in m["defects"]) for m in escapes])
    show("Good modules rejected", [f"{m['family']}/{m['name']}: {m['result']} {m['findings'][:5]}" for m in rejects])
    show("Defects missed on modules rejected for another reason", [
        f"{m['family']}/{m['name']}: {d['cls']} {d['magnitude']} at {d['at']}, {d['what']}"
        for m, d in defects if d["what"] != "found" and m["result"] != "OK"])
    show("False alarms", [f"{m['family']}/{m['name']}: {m['findings'][:5]}" for m in mods if m["false_alarms"]])
    within = len(escapes) <= ESCAPES and len(rejects) <= FALSE_REJECTS
    print("\n**" + ("The pass mark is not met" if not within else f"No verdict yet: {len(missing)} modules have no result" if missing
                    else "PASS") + "**" + ("" if a.tier == "exam" else " (practice: counts only)"))
    return 0 if (within and not missing) or a.tier != "exam" else 1


if __name__ == "__main__":
    sys.exit(main())
