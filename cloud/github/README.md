# Dataset v4 on GitHub's free runners (V4G)

The same 775 cases and view plans as `data/chain_v4.sh` on the laptop, split over GitHub Actions
jobs by [plan.py](plan.py). Standard runners are free for a public repository.

| Limit (GitHub Free, checked 29 Dec 2026) | |
|---|---|
| Minutes per month | none for a public repository |
| Jobs at once | 20, each 4 vCPU and 16 GB (GitHub Pro: 40). The workflow caps itself at 12 (`max-parallel`) |
| Longest job | 6 h |
| Jobs in one matrix | 256 (the largest here is 109) |

GitHub's terms allow testing the software in the repository, and say excessive use can get access to
the runners restricted. Run what is needed, not sweeps for their own sake.

## Running it

1. The workflow has to be on `main` before GitHub will start it.
2. `bash cloud/github/start.sh smoke`: the tests, the 118 fixed known cases, and one case per defect
   family on both setups. Read the time per case and the peak memory in the job logs.
3. `bash cloud/github/start.sh full`: refuses unless the known cases passed on the laptop for exactly
   this code. The 30 clean modules run first, per plan and setup. The rest starts only if they show no
   systematic false alarms. It ends with the s1 / s0 plan verdict (`plan_accept`).
4. If a job fails, use "Re-run failed jobs" on the run's page. Finished jobs are kept.
5. `bash cloud/github/get.sh`: downloads the merged results into `data/dataset_v4g_<run id>/`.
6. `python3 cloud/github/compare.py data/dataset_v4 data/dataset_v4g_<run id>/s1`: every case that both
   machines ran must agree.

Logs and results of a public repository's runs can be read by anyone with a GitHub account.

`plans/` holds task 2.9's view plans (`data/plan29/{s1,s0}/arm_fixed`): inputs, copied here because
`data/` is not in git.
