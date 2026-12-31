# Dataset v6 on GitHub's free runners (V6G)

The same 775 cases as v5 (same seeds and placements), after fixlist F17–F21, with the `fixed` and
`fixed+arm` setups on the s1 view plan. v4 compared s1 with s0 and accepted it, so s0 is not run
again. F18 changed the shape of every simulated weld, so compare post-weld cases with v5 by their rates;
pre-busbar and pre-weld cases can be compared one by one. [plan.py](plan.py) splits the cases over GitHub Actions jobs. Standard runners are free for a
public repository.

| Limit (GitHub Free, checked 29 Dec 2026) | |
|---|---|
| Minutes per month | none for a public repository |
| Jobs at once | 20, each 4 vCPU and 16 GB (GitHub Pro: 40). The workflow caps itself at 12 (`max-parallel`) |
| Longest job | 6 h |
| Jobs in one matrix | 256 (the largest here is 79) |

GitHub's terms allow testing the software in the repository, and say excessive use can get access to
the runners restricted. Run what is needed, not sweeps for their own sake.

## Running it

1. The workflow has to be on `main` before GitHub will start it.
2. `bash cloud/github/start.sh smoke`: the tests, every known case (all three setups), and one case
   per defect family on both setups. About 1.5 h: the quick checks first (~15 min), then the known cases
   on all 12 machines. Read the `known-cases` job's summary, the time per case and the
   peak memory.
3. `bash cloud/github/start.sh full`: refuses unless the known cases passed for exactly this code, in
   the smoke run or on the laptop. The 30 clean modules run first, per setup. The rest starts only if
   they show no systematic false alarms. It ends with the results per class (`validate`).
4. If a job fails, use "Re-run failed jobs" on the run's page. Finished jobs are kept.
5. `bash cloud/github/get.sh`: downloads the merged results into `data/dataset_v6g_<run id>/`.
6. `python3 cloud/github/compare.py data/dataset_v5g_52781261519/s1 data/dataset_v6g_<run id>/s1`:
   what the fixes changed, case by case.

Logs and results of a public repository's runs can be read by anyone with a GitHub account.

`plans/` holds task 2.9's view plans (`data/plan29/{s1,s0}/arm_fixed`) and 1.5's (`data/coverage`, as
`arm15`, for the `arm` known cases): inputs, copied here because
`data/` is not in git.
