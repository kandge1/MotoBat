# Dataset v7 on GitHub's free runners (V7G)

The same 775 cases as v6 (same seeds and placements), after the detector fixes from F23 on, with the `fixed`
and `fixed+arm` setups on the s1 view plan. Every case can be compared one by one with v6.
[plan.py](plan.py) splits the cases over GitHub Actions jobs. Standard runners are free for a public
repository.

| Limit (GitHub Free, checked 29 Dec 2026) | |
|---|---|
| Minutes per month | none for a public repository |
| Jobs at once | 20, each 4 vCPU and 16 GB (GitHub Pro: 40). The workflows cap themselves at 16 (`max-parallel`) and never run at the same time |
| Longest job | 6 h |
| Jobs in one matrix | 256 (the largest here is the exam's 112) |

GitHub's terms allow testing the software in the repository, and say excessive use can get access to
the runners restricted. Run what is needed, not sweeps for their own sake.

## Running it

1. The workflow has to be on `main` before GitHub will start it.
2. `bash cloud/github/start.sh smoke`: the tests, every known case (all three setups), and one case
   per defect family on both setups. About 1¼ h: the quick checks first (~15 min), then the known cases
   on all 16 machines. Read the `known-cases` job's summary, the time per case and the
   peak memory.
3. `bash cloud/github/start.sh full`: refuses unless the known cases passed for exactly this code, in
   the smoke run or on the laptop. The 30 clean modules run first, per setup. The rest starts only if
   they show no systematic false alarms. It ends with the results per class (`validate`).
4. If a job fails, use "Re-run failed jobs" on the run's page. Finished jobs are kept.
5. `bash cloud/github/get.sh`: downloads the merged results into `data/dataset_v7g_<run id>/`.
6. `python3 cloud/github/compare.py data/dataset_v6g_52917017173/s1 data/dataset_v7g_<run id>/s1`:
   what the fixes changed, case by case.

## The exam (V7GEXAM)

4,000 modules the detector was never built or tuned on: 3,000 bad, 1,000 good, random sizes and places, `fixed+arm`
only. It is run once, after the detector is frozen, on code that passed the smoke run.

**Pass mark, set before the run:** no bad module let through, at most 5 good ones rejected. A bad module that gets
through counts whatever the reason, a weld drop in a place no scan can see included. The result says apart from that
which misses the detector had in view and which it did not.

1. `bash cloud/github/start.sh exam`: 112 jobs of about 3 h, 16 at a time, about 21 h. It refuses a second time.
2. If a job breaks, "Re-run failed jobs" on the run's page: the same code and the same modules.
3. `bash cloud/github/get.sh`: the result is `exam.md`. `python cloud/github/exam.py data/dataset_v7g_<run id>/s1` makes it again.

## Checking a change before it is committed

"Pre-V7G Checks" ([checks.yml](../../.github/workflows/checks.yml), [checks.py](checks.py)) reruns a list
of cases with the detector as it is in the working folder. The uncommitted change goes along with the run,
so nothing has to be committed to try it. The result never counts as the smoke run.

1. Write the list, one `<setup> <tier>/<family>/<name>` per line, e.g. `fixed+arm pod/cell_shift/L1_0.16_s0`.
   The practice exam's modules work too (`python -m defectgen.dataset --tier practice --list`); the exam's are
   refused, because the exam is run once.
2. `python3 cloud/github/checks.py start "what is checked" LIST --dry` shows what would be sent and how
   long it takes. Without `--dry` it starts. The first machine also runs all of `defectgen/tests`.
3. `python3 cloud/github/checks.py get`: downloads the newest run into `data/checks_<run id>/<setup>/`,
   in the dataset's layout, so `compare.py` works on it.

Logs and results of a public repository's runs can be read by anyone with a GitHub account.

`plans/` holds task 2.9's view plans (`data/plan29/{s1,s0}/arm_fixed`) and 1.5's (`data/coverage`, as
`arm15`, for the `arm` known cases): inputs, copied here because
`data/` is not in git.
