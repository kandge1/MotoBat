# V8G: blind spots first, then a realistic scan

**One question this file answers: what changes after the exam (V7GEXAM), in what order, and how do we know each
step helped?**

*Draft, 1 Jan 2027, written while the exam runs. The detector stays frozen until the exam is over. The exam's own
misses get added to section 1 when it ends. Nothing here is built yet, except the measuring script.*

Two things belong together here. The extra passes that close the blind spots look down into narrow gaps between
bright metal parts, and that is where a real laser scanner gives its worst data. A fix tuned on perfect scans could
fall apart on real ones. So the blind spots are fixed first, in the perfect world, where the gain can be measured
on its own. Then realism is switched on, and the same fix has to hold.

## 1. What slips through today

A particle or a weld drop is found if enough scan points land on it **in one view**. The limit is sharp:

| | Points needed | Evidence |
|---|---|---|
| Loose particle | 8 | 44 of 44 with 8 or more found, 0 of 16 with fewer (775 modules, practice exam, first exam parts) |
| Weld drop | about 12 | none of the 147 found had fewer than 12 |

So the blind spots can be measured without running the detector: scatter thousands of particles, and count the points
each one gets. [analysis/blind_spots.py](../analysis/blind_spots.py) does that in half a minute.

| Case | Too few points today | With extra straight-down passes |
|---|---|---|
| Particle on a cell top, before the busbars (what the exam tests) | **about 4 %** | 0.2 % with 2 passes along the module |
| Particle anywhere, before the busbars | 4.7 % (8.3 % near the terminals) | 0.2 % with 4 passes |
| Particle anywhere, after the busbars | 1.8 % (more than half of those down on a cell top, 23 of 40) | 0.3 % with 3 passes |
| Weld drop | about 1 % | 0.4 % with 5 passes, 0.15 % with 10 |

**Why particles are worse.** Before the busbars go on, the only views straight down are the fixed scanner and three
camera snapshots. Where a terminal shades the fixed scanner, the snapshots are all that is left, and their points are about 0.5 mm
apart: 1 to 4 points on a 0.5 mm particle. The seven passes of F32 were only added after welding.

**Two more kinds of miss, which no scan angle fixes:**
- *A drop beside a weld that is already out of limits* is not reported (5 so far). `_lumps` leaves such a weld to its
  own finding. The module is rejected anyway, so nothing ships, but the report is incomplete.
- *A drop in clear view, refused* (1 so far: exam module b0799, 20 points, 0.063 mm², near a busbar's edge). Cause not known yet.

**What the exam does not test.** The generator puts particles only on cell tops, 14 mm or more from a terminal, and
always as a bright metal ball. Real ones are also dark, flat or fibrous, and land anywhere.

## 2. Step A: close the blind spots (perfect scans)

| # | Change | Where | Done when |
|---|---|---|---|
| A1 | Straight-down passes before the busbars (start with y = ±20 and ±57.5 along the module) and after them, look-only as in F32 | view plans, `inspection_plan.py` | `blind_spots.py`: 0.3 % or less at every stage, and the arm's planner flies them all |
| A2 | More passes across the module after welding, only as many as pay for their time | view plans | drops with too few points: 0.5 % or less |
| A3 | Why b0799's drop was refused | `detect.py` | found, with no new false alarm |
| A4 | Report drops beside a bad weld too | `_lumps` in `detect.py` | the 5 known ones are named |
| A5 | Particles anywhere, and after the busbars too | `dataset.py`, new families so that old modules keep their seeds | in the case list |
| A6 | Every exam miss, and practice module b0065, becomes a known case | `known_cases/cases.yaml` | they pass |

Cost in robot time: about 4 s per pass, going by F32 (7 passes took 27 s). Each pass must be checked for reach: only the ones at
y = ±57.5 and across the module have been flown in the planner, and only after welding.

**Gate A:** smoke run, then all 775 modules. No bad module through, no good one newly rejected, particles and drops both
better than V7G. Only then realism.

## 3. Step B: realism, one factor at a time

Each factor is a switch that is off by default, so V7G can always be reproduced exactly (the sensor model's hash stays
pinned). Values marked **A** are assumptions to be replaced by a source before they count.

| # | Factor | In the simulation | First value | What it will probably hurt |
|---|---|---|---|---|
| B1 | **Laser spot has a width** | average several rays per point, so that a step edge reads heights in between | 0.07 mm on the fixed scanner (derived, `sensors.yaml`), arm **A** | the small-drop rule, which relies on clean edges (F32, "Still open"); cell position may get better |
| B2 | **Robot position error** | each pass shifted and turned a little, new for every scan, plus the error of the scanner's mounting calibration | **A** 0.05 mm per pass | lining the passes up with each other, weld readings |
| B3 | **Every part a little off** | all parts inside their limits at once, and not perfectly flat. The exam has the positions already, not the shapes | spread as in the exam, flatness **A** | good modules rejected |
| B4 | **Laser light bouncing between parts** | a second bounce off bright metal gives false points | on or off, strength **A** | the new passes: false points appear in the same gaps they look into |
| B5 | **Surfaces vary** | reflectance drawn per part (oxide, oil, heat tint), not one value per material | **A** | points lost on dark or very shiny spots, so fewer than 8 on a particle |
| B6 | **Real particles** | dark plastic, flakes and fibres beside metal balls | sizes as now | particles found |

B4 is the biggest known gap in the sensor model (`project_plan.md` §4B.3) and the most work. It comes last of the sensor factors, so that the
others are not held up by it.

**How each factor is tested.** A small set of about 150 modules (60 before the busbars, 30 with them, 60 welded; a third of
them good) is run once with the factor at its normal value and once at twice that. That shows what it costs and how much room
there is. Then all factors together: if that is clearly worse than the single ones added up, two of them make each other worse.

**Gate B:** all factors on at their normal values, 775 modules: no bad module through, at most 1 good one in 200 rejected.
If it fails, the detector is fixed and the run repeated.

## 4. Step C: freeze, and a new exam

V7GEXAM can't be used again: its misses will have been studied. **V8GEXAM** is 4,000 modules from new seeds, all
realism on, particles anywhere. Same strict mark: no bad module through, at most 5 good ones rejected.

## 5. Order and machine time

GitHub, 16 machines, one run at a time. A new pass adds about 50 s per module to the simulation (F32).

| | Run | Time |
|---|---|---|
| 0 | V7GEXAM finishes, its misses sorted into: too few points, refused, other | running |
| 1 | Step A, smoke + 775 | about 8 h |
| 2 | B1, B2, B3, B5, B6: 2 small runs each | about 1¼ h each, 12 h |
| 3 | B4: 2 small runs | 2½ h |
| 4 | All factors: small set, then 775 | about 8 h, more if the detector needs fixing |
| 5 | V8GEXAM | about 30 h |

Before step 5, try a wider point spacing on the long passes: it may bring the exam's time down without losing particles.

## 6. Rules while the exam runs

- Nothing in `defectgen/` changes, on any branch that reaches `main`.
- V8G gets its own branch and worktree from `main`, and stays off `main` until the exam is over.
- `V7GEXAM` is judged by the strict mark as agreed, whatever this plan says.
