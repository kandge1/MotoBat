# MotoBat — Fix List

**One question this file answers: what is known to be wrong right now, and where does each thing
belong?**

This is a working checklist, not a reference. When an item is done, strike it through with the
date (`~~item~~ — **done 5 Nov 2026**`) rather than deleting it, per the house style in
`module_spec.md` §5. When an item turns out to be a decision rather than a fix, move it to
`project_plan.md` and leave a pointer here.

Section references like §4A.4 point into `project_plan.md`; §7 and §12 point into
`module_spec.md`.

*Last updated: 14 Nov 2026. **§F is new**: nine findings from the 1.7 dataset (F5: run speed, first pass done 12 Nov; F6: the arm plan and detector faults the arm column exposed, fixed 12 Nov; F7: the v2 rerun's arm false alarms, fixed 13 Nov; F8: spatter drops F7's threshold lost, fixed 14 Nov; F9: one-terminal arm cell poses, fixed 14 Nov). F1 and F2 are
geometry against tolerance contradictions, F3 and F4 detector limitations. D1 now matters more: the
dataset's in-spec / out-of-spec labels rest on the tolerances. A, B, C and E are closed (1 Nov and 4 Nov).*

---

## 0. Resolved on 1 Nov 2026 — recorded so they are not re-asked

| Question | Answer |
|---|---|
| What is `AS_108261` in the mount STEP? | **Keyence LJ-X8200.** The mount carries Zivid 2+ M60, LJ-X8200 and `Mount v3`. No midiCam2, which matches the 28 Oct decision. |
| LJ-X8200 head mass | **1200 g** (S — user). This was the missing figure blocking the payload sum. |
| midiCam2 on the wrist | Future version only, if the Zivid's 2D proves insufficient. Gated on task 1.11. |
| Flange pattern | **DT, not DTP** — 63 mm PCD, measured and independently verified by the user, 1 Nov 2026. See C2. |
| Is the Zivid FOV volume in the CAD? | **No.** The product name `Zivid 2 Plus M60 with FOV v1` is just Zivid's download filename. The cone will be generated in code for TF2 / RViz. |
| `Mount v3` material | **AL-5052.** |

---

## A. CAD re-exports — ✅ closed 1 Nov 2026

- [x] ~~**A1 — Export `terminal_pos` and `terminal_neg` as separate STLs.**~~ — **done
      1 Nov 2026.** Exported as `cell_can`, `terminal_pos`, `terminal_neg` in both STEP and STL,
      one solid each, correctly named products. This completes §7's 12-body list and unblocks the
      terminal-height and terminal-tilt defect classes in task 1.2.
      **Standing rule that came out of it:** the generator loads `cell_can` + the two terminals,
      **never** `cell_assembled` — the assembled cell is a single merged mesh with no terminal to
      transform, and exists only for renders.

- [x] ~~**A2 — Decimate `inspector_flange.stl`.**~~ — **deferred by decision, 1 Nov 2026.** The
      detail is wanted and the file is under the 100 MB limit. Note that §9 only requires
      *collision* geometry to be simple, not visuals, so the detailed mesh and a cheap collision
      proxy can coexist. **Revisit on performance, not on the limit:** if RViz or Gazebo turns
      sluggish, or `defectgen` ray-casting is slow, this file is the first suspect, since the
      sensor models intersect against every triangle in it.

- [x] ~~**A3 — Exclude the Zivid FOV volume from collision and visual.**~~ — **not applicable,
      1 Nov 2026.** There is no FOV geometry in the file. Generating it in code is the better
      approach regardless: it can follow the datasheet's 300–1100 mm working range instead of
      being frozen at one distance. The warning stays recorded in §4A.4 in case an FOV solid is
      ever imported.

- [x] ~~**A4 — Confirm `Mount v3`'s material.**~~ — **done 1 Nov 2026, AL-5052.**
      **Correction carried into §4A.4:** do **not** set the camera bodies to a material and read a
      total assembly mass. They are placeholder shells; a hollow plastic Zivid weighs nothing like
      a real one. Read `Mount v3`'s mass **in isolation** and add the datasheet figures
      (Zivid 1.0 kg, Keyence 1.2 kg). The LJ-X8000A controller is not on the arm and must not be
      added — though its cable routes through the wrist, which is an open §4A.4 design question.

---

## B. Repository structure — ✅ closed 1 Nov 2026

- [x] ~~**B1 — `src/battery_description/` is not a package and breaks the prefix rule.**~~ —
      **done.** The directory is gone; its contents folded into `motobat_description`. This avoids
      creating a second package that would hold nothing but geometry, which §3.7 warns against.
- [x] ~~**B2 — Rename `models/` to `meshes/`.**~~ — **done.**
- [x] ~~**B3 — Decide whether STEP ships inside the ROS package.**~~ — **done: it does not.**
      STEP lives in `cad/` at the repo root, so the package ships only what Gazebo and MoveIt
      actually read.

Also done in the same pass: **every file renamed to its §7 body name** (`Bus bar long.stl` →
`busbar_series.stl`, and so on). Spaces in paths are awkward in URDF, SDF and shell, and matching
§7 means a filename, a Fusion User Parameter prefix and a generator config key all read the same.
All moves were made with rename detection intact, so file history follows.

Resulting layout — see `project_structure.md` §2 for the reasoning:

```
cad/
  module/            15 × .step   (12 bodies + cell_assembled + module_assembled)
  inspector/         inspector_flange.step
src/
  motobat_description/
    meshes/
      module/        15 × .stl
      inspector/     inspector_flange.stl
```

---

## C. Documentation corrections — ✅ closed 1 Nov 2026

- [x] ~~C1 — §4A.4: `AS_108261` → Keyence LJ-X8200~~
- [x] ~~C2 — §4A.4: flange is **DT**, 63 mm PCD, ISO 9409-1-63-4-M6; adapter clearance holes on
      PCD 63~~ — **done.** How it was settled, recorded for the write-up: opposite hole centres
      *are* the pitch circle diameter, and they measure 63 mm against the DTP's 50. The 5 mm holes
      (M6 tapping drill) and 6 mm keying hole (Ø6 H7 dowel) are common to both variants and do not
      discriminate — only the PCD does. This agrees with the URDF being `hc10dt`, so the proposal
      naming the HC10DTP was the error. **One item moved to D: the ø31.5 centring diameter.**
- [x] ~~C3 — payload sum with working~~ — **done**, ≈ 2.5–3.0 kg of 10.
- [x] ~~C4 — remove "Keyence head mass TBD"~~ — **done.**

---

## D. Still open

> **None of these block the current task.** Task 1.1 needs the CAD, and the CAD is done. Each
> item below gates a *specific later* task, listed in the table. Carry on with 1.1; come back to
> each one when the task it gates comes up.

Ordered by what each can cost, worst first.

| # | Item | Blocks | Can it change a conclusion? |
|---|---|---|---|
| D1 | MDPI 0.1 mm tolerance | results 1.8–1.12 | **Yes** |
| ~~D2~~ | ~~Module-line cycle time~~ — **answered 25 Nov 2026 in task 2.7** (sourced; see D2) | task 2.7 | was **Yes** |
| D3 | CMC component height | next CAD pass on the CMC | No — a design decision |
| D4 | `Mount v3` mass | task 2.3 write-up | No |
| D5 | ø31.5 centring diameter | nothing, unless physically built | No |

---

### D1 — Confirm the 0.1 mm adjacent-terminal tolerance from MDPI *Batteries* 6(3):47

**What it is.** The claim that adjacent terminals must match within ±0.1 mm. §4 attributes it to
that paper but says it came "via search" — from a search result, not from reading the paper.

**What it costs.** This number is load-bearing for the whole project. It sets the defect size,
which drives the entire §3.7.3 sensor analysis (σ ≲ D/3, sample spacing ≲ D/2) — which is *why*
the Zivid screens and the profilometer adjudicates. It also sets the defect severity ranges in
task 1.2 and is the justification that this inspection is worth doing at all.

If the paper says 0.2 mm, or says 0.1 mm about a different quantity, or measures it differently,
the sensor argument shifts underneath the results. **This is the one item in D that can
invalidate a conclusion rather than just leave a gap.** §3.7.9's "source before claiming results"
exists for exactly this.

**To close.** Read the paper itself.

### D2 — A module-line cycle time

**What it is.** Seconds per module on a real prismatic module assembly line.

**What it costs.** The headline question (§3.7.6) is whether an arm finds what a fixed line-scan
misses **and what it costs in cycle time**. Task 2.7 will produce "the arm takes N seconds per
module." Without an industrial figure to compare against, there is no way to say whether N is
acceptable or disqualifying — you get the coverage and recall half of the result and no verdict
on feasibility.

A 1.5–2.5 s/unit figure appears in proposal §3.2, but it is unsourced and may be per *cell
placement* rather than per module. Those are very different numbers, and using the wrong one
would make the arm look either trivially fine or hopelessly slow.

**To close.** Find a real module-line takt, or state the assumption explicitly in the README's
Limitations section rather than quietly adopting the proposal's number.

**Answered 25 Nov 2026 (task 2.7, arm lane).** Two sourced figures, read on the pages themselves:
**59 s per module** on a fully automated module line (PIA Group, reference "Fully automated
production line for battery packs": "Cycle time: 59 sec/module | 184 sec/pack"), and **4–7 min per
module** for a 12-cell prismatic module (batterydesign.net, "Battery Assembly Times", Peugeot e208:
"Assembly time per module ~ 4 to 7 minutes/module"). An 18 s module takt attributed to AMD Machines
in search results is **not** on their case-study page and is not used. The proposal's 1.5–2.5 s is
not used either. 2.7's verdict against 59 s is in `status_update.md`, task 2.7.

### D3 — CMC component height

**What it is.** The cover underside sits at z = 105.5 and the bare CMC board tops out at 104.1,
leaving **1.4 mm** of headroom for anything mounted on that board (§5 height check).

**What it costs.** 1.4 mm is almost certainly not enough for a realistically populated board: an
electrolytic capacitor is 5–10 mm, a 0.1" header ≈ 8 mm, and even a modest SMD connector is
2–4 mm. Model a populated CMC and it will clip straight through the cover. Raising the walls is
not available — that breaks the 108 mm envelope.

Three ways out, none expensive:

1. Model the CMC as a **bare board**, no components. Nothing measures it, so this is likely fine.
2. **Recess the cover** locally over the CMC.
3. Accept the interpenetration — the cover is opaque and nothing inspects underneath it.

**Why it is listed at all.** Not because it is hard, but because deciding late means discovering
the clash at an assembly fit-check after the board is modelled. It is a decision, not a research
gap.

### D4 — `Mount v3` mass

**What it is.** The adapter plate's mass, now that the material is set to AL-5052.

**What it costs.** Very little. §4A.4's payload reads "≈ 2.5–3.0 kg" because plate + cabling is
a guessed range; with the real plate figure it becomes computed rather than estimated. You are
at roughly 3 kg of a 10 kg payload either way, so no design decision turns on it — but it is a
number that goes in the write-up and it is currently tagged **D** with a missing input.

**To close.** Read `Mount v3`'s mass **in isolation** and add the datasheet figures (Zivid
1.0 kg, Keyence 1.2 kg). Do not read a whole-assembly mass — the camera bodies are placeholder
shells and whatever material they carry is meaningless (see A4).

### D5 — The ø31.5 centring diameter

**What it is.** On a tool flange the bolts only clamp; a spigot — a boss on the robot seating
into a recess in the plate — is what centres the plate concentrically. ø31.5 is that diameter.
It came from SMC's catalogue for the **DTP**, and the flange is a **DT**, so the figure now has
no source.

**What it costs.** Nothing in this project. §4A.4 already states the plate is a fixed joint to
`s3_tool0` in simulation, with bolts and pins not simulated. No result depends on it.

It would matter if the mount were ever physically built: a wrong centring diameter means the
plate either will not seat or seats loose, and loose means its position depends on how the bolts
were tightened — which would break the CAD-to-URDF correspondence that §4A.4 calls ground truth.

**Why it is listed at all.** It was tagged **S** when it was really **A**. Leaving a wrong
confidence tag in place is precisely what the S/D/A/M system exists to prevent, so it gets
demoted and recorded rather than quietly kept.

**To close.** Yaskawa's HC10DT manual drawing.

---

**Watch item, not a task.** `inspector_flange.stl` at 99 MB — revisit only if performance
suffers (A2).

---

## E. Found by building the generator — 1 Nov 2026

Loading every mesh and comparing it against `module_spec.md` turned up things no amount of
reading would have. Both are recorded as strict `xfail`s in `defectgen/tests/`, so the suite is
green today and will fail loudly the moment each is fixed — telling you to delete the marker.

- [x] ~~**E1 — Re-export `terminal_neg` without the fill plug.**~~ It exports 38.5 wide against
      `terminal_pos`'s 22, so the plug is merged in. *Downgraded 3 Nov 2026.* The 153.5-wide
      module this was blamed for was a generator bug: the part was placed by its bounding-box
      centre instead of its pad centre, which pushed the plug outboard. Measured against the
      Fusion `cell_assembled`, the plug runs inboard. Fixed in `parts.py` (`pad_datum`), together
      with `+`/`−` on swapped sides and flipped cells whose terminals were not turned
      (`module.cell_transform`). The module is now 151.0 wide. What remains: a height or tilt
      defect on a `−` terminal also moves the plug, which is part of the can. *Blocks: nothing.*
      Tests: `test_parts.py::test_terminals_have_matching_footprints` (strict xfail),
      `test_module.py::test_terminals_sit_where_the_fusion_cell_has_them`.
      *4 Nov 2026:* still open — `cell_can` and `terminal_neg` were not part of the 6fb58f8 re-export.
      *Closed 4 Nov 2026 — by design.* The fill plug on the negative terminal is a feature: the
      terminals' asymmetric lengths key into the carrier, which is pocketed for the plug, so a cell
      put in backwards cannot take the carrier. A height or tilt defect on a `−` terminal moving the
      plug with it is therefore correct. The strict xfail is replaced by
      `test_parts.py::test_terminals_are_asymmetric_so_the_carrier_can_key_them`.

- [x] **E2 — The CMC overruns the cover by 0.2 mm.** *Not real (3 Nov 2026).* The arithmetic used the
      carrier's top (102.0) as the CMC seat. In `module_assembled` the CMC sits flush on the carrier
      deck at 98.0 → 101.2, between the pegs, leaving 3.8 to the wall top. Fixed with
      `carrier_deck_h: 3.0`; `test_budgets.py::test_cmc_clears_the_cover` now passes.

- [x] **E3 — `busbar_carrier.stl` is 7.0 tall; the carrier inside `module_assembled` is 8.0.** The
      assembly's carrier has CMC mounting pegs to z = 103.0 (223.6 mm² of top faces) that the
      standalone export lacks. Re-export the carrier from the current Fusion design and set
      `carrier_h` to match. The standalone export also has wide bosses at z +5.6 that reach under
      solid CMC board (48 of 264 sampled points), so on it the CMC would ride 2.6 high on the
      bosses. Until the re-export, `settle.py` leaves the CMC at the assembly's deck height
      instead of settling it.
      *Resolved 4 Nov 2026:* the user re-exported the carrier (commit 6fb58f8). Both it and the assembly's carrier are 7.0 tall; the 8.0 seen earlier came from the previous assembly. One mismatch is left, see E6.

- [x] **E4 — Six cells in `module_assembled` face the wrong way for 3P4S.** Cells 3, 6, 7, 9, 10
      and 11 are rotated against the rest of their parallel group. By fill-plug side the assembly
      is three blocks of four — cells 0–3 one way, 4–7 the other, 8–11
      the first — which is a 4P3S layout, while its busbars are 3P4S. 3P4S needs
      [0–2][3–5][6–8][9–11] alternating. The generator follows spec §2.
      *Resolved 4 Nov 2026:* module_assembled is now 3P4S. `test_module.py::test_module_matches_the_fusion_assembly` checks every generated part against a body of it to 0.05 mm. It runs the chain from group 0's positive end, so the generator now flips the even groups (`module.is_flipped`).

- [x] **E5 — The carrier sits on the fill plugs.** The plug merged into `terminal_neg` stands 5.0
      above the cap; the carrier's underside is on the cap with no pocket over the plug, so every
      negative terminal overlaps the carrier by ≈ 1426 mm³ — in `module_assembled` too. Either
      pocket the carrier over the plugs or model the plug at its real (much lower) height as a
      can feature. Every plug clashes regardless of which way its cell faces, so the carrier has
      no keying pockets at present (the user recalls designing keying that may have been lost
      while simplifying the carrier). Until fixed, `settle.py` rests the carrier on the terminal
      pads only (`_pad_only`).
      *Resolved 4 Nov 2026:* the re-exported carrier clears every fill plug, and `settle.py` no longer rests the carrier on the pads alone. A cell put in backwards does not fit: its plug lifts the carrier 2.9 mm (realistic demo) to 5.0 mm, which is the keying working (`test_a_reversed_cell_keeps_the_carrier_from_seating`).

- [x] ~~**E3 — `cmc` is non-manifold**~~ — **closed as not-a-defect.** It has no holes, so a ray
      cannot leak through it. The generator checks for holes rather than strict two-manifoldness,
      because CAD parts whose sub-bodies sit exactly face-to-face always go non-manifold once
      duplicate vertices merge, and nothing downstream cares.

**Six dimension corrections** also came out of this and are already written into
`module_spec.md` §5 — walls 101.0, carrier 7.0, busbar width 12, busbar lengths 64.5 / 148.5,
CMC 250 × 50 × 3.2, overhang rule `n × 28 + 8.5`. Z now closes at 107.0, not 107.5.

- [x] **E6 — The standalone `cmc.stl` and `busbar_carrier.stl` disagree with `module_assembled`.**
      `cmc.stl` was last exported at 2de6caa; its twelve 6 mm peg holes sit about 0.5 mm off the
      carrier's pegs along X, so half of every peg is under solid board. `busbar_carrier.stl` also
      has 12 pegs where the carrier in `module_assembled` has 8 (none at x ≈ ±22.5). The assembly
      itself is consistent. Re-export both standalone files from the assembly. Until then the CMC
      is left at its deck height and not settled (`settle.ORDER`).
      *Closed 4 Nov 2026:* the user re-exported both from the assembly. The 0.5 mm hole offset was never in the CAD: the CMC can be laid in at 90 or 270 deg with identical extents, and the loader picked the wrong one. Its hole pattern is 0.5 mm off-centre, so it showed as offset. `parts.py` now turns it 270 deg, and `test_cmc_holes_sit_on_the_carrier_pegs` checks all 12 holes against the pegs to 0.05 mm. The CMC is held by its pegs and rides with the carrier (`settle._carry_cmc`) instead of being settled.

- [x] **E7 — Busbars sit in carrier slots with zero side clearance.** A busbar moved 0.2 mm / 0.1°
      can no longer drop into its slot, so settling rests it on top of the carrier, exactly 1.000 mm
      high. That is what a zero-clearance part does, but real slots have a sliding fit for exactly
      this reason, and it makes realistic busbar errors read as 1 mm lift-off. Zero clearance is
      right for *mating* faces (spec §7: the gap is the measurement); it is wrong for *locating*
      fits. Give the busbar slots (and any other locating feature: terminal windows, CMC pegs) a
      design clearance in Fusion. A typical starting point is 0.2–0.3 mm per side; the user decides.
      *Closed 4 Nov 2026:* the user added 1.5 mm relief per side on the busbar slots. A busbar moved 0.2 mm / 0.1 deg, or 1.2 mm sideways, now drops into its slot.

---

## F. Found by the 1.7 dataset — 9 Nov 2026

The dataset scores every reading against the tolerances in `defectgen/configs/detect.yaml`. Most of
those are tagged **A** (assumed; §3.7.9 item 2). Where the generated geometry and two tolerances
cannot both hold, an in-spec part is rejected *correctly*, so the result is about the spec or the
CAD, not the detector. Write-up: `project_plan.md` §4B.6, "A strip that moves with the defect".

| # | Item | Kind | Blocks |
|---|---|---|---|
| F1 | Carrier 0.16 high lifts busbars past the 0.15 gap tolerance — **decided 18 Nov 2026**: carrier tolerance ≤ gap tolerance (0.15), applied at dataset 2 | tolerance contradiction | in-spec false-reject rate of `carrier_seating` (1.8) |
| F2 | Busbar 0 rests 0.5 mm high after an in-spec 0.1 mm Y shift — **found 18 Nov 2026**: one carrier tab at 0.05 mm clearance, **fixed 29 Dec 2026** in the exported STL and STEP; the Fusion design still has it | CAD check | in-spec false-reject rate of `busbar_shift` (1.8) |
| F3 | Narrow beads over-read in width — **accepted 18 Nov 2026**, revisit with the welding follow-up | detector limitation | in-spec width false rejects (1.8) |
| F4 | Weld bow measure has ~no margin to its tolerance — **accepted 18 Nov 2026**: ~1 per 1000 modules until a seam limit is sourced | detector limitation | false-alarm rate (1.8) |
| ~~F5~~ | ~~Arm cases run on one core: ~270 s per welded module~~ — **first pass done 12 Nov 2026**: 1.6–2× faster, results unchanged | speed | cheap reruns: 1.13 held-out set, any detector change |
| F6 | The arm column measured a flawed arm plan: FOD 60 %, in-spec welds rejected, wall dents 12/20 — **fixed 12 Nov 2026**, arm column to be rerun | coverage + detector | a fair fixed-vs-arm verdict (1.10) |
| F7 | The v2 arm rerun raised 1,126 false-alarm regions in 9 of its first 128 modules, plus 7 single ones — **fixed 13 Nov 2026**, rerun v2 stopped | detector | a false-alarm rate that means something; the v2 run was spending 30 h on it |
| F8 | F7's honest dim-ray threshold lost fixed spatter drops: evidence spread over a region — **fixed 14 Nov 2026** (a small compact group is a region on its summed evidence; first form withdrawn: it drew foam-edge lines) | detector | spatter detection rate on both setups (1.8) |
| F9 | Arm cells placed from one terminal: a 0.08° yaw step on a 57.5 mm lever moved unmoved cells 0.1 mm in the module as measured — **fixed 14 Nov 2026** (both terminals) | detector | arm false-alarm rate; arm cell yaw / position (1.8, 1.9) |
| F10 | v3 (dataset 1): FOD 0.4 mm escapes, a false FOD on foam, two wrong-class calls, spatter partly found, in-spec over-reads, and a wrong-class false alarm the scorer does not count. a, c, h **fixed 16 Nov 2026, confirmed 17 Nov** (check run `data/check_f10.sh`: 249/249 known cases, null sweep 0 false alarms fixed, 1 arm = b). **b, h (detector side) and k fixed 18 Nov, confirmed 19 Nov** (branch `fixlist/1_X`, check `data/check_fixlist.sh` → `data/dataset_fx1/`: 253/253 known cases; false alarms fixed 0 / 267, arm 0 / 277; recall unchanged on both setups). d is the generated flush weld, not the detector; e, f, g, i, j stated (sensor class or design) | detector + scorer | arm POD (1.10); an honest false-alarm rate (1.8); v4 (realism) must start from the fixed detector |
| F11 | v4's arm column flies task 2.9's minimum-time plan, scored **with** the fixed pass: a `fixed+arm` setup, a plan-folder option, and an acceptance test for the one-point-under plan — **requested 26 Nov 2026 from the arm lane; first pass done 13 Dec 2026** (`--setups fixed+arm --plans`, `plan_accept.py`) | dataset setup + plan | the v4 fixed-vs-arm comparison at a real cycle time (2.7, 2.9) |
| F12 | A part resting on a FOD chip never inherits the `fod` cause: weld damage FOD caused is labelled `unattributed` — **found 27 Nov 2026 by the Phase 3 lane; fixed 19 Dec 2026** | generator (labels) | which defect a bad seam is credited to (3.4's pre-weld reject credit); no detection result |
| F13 | Two more in-spec / don't-care limits that still give bad welds: terminal tilt 0.248° (in spec) and FOD 0.10–0.15 mm (don't care) — **found 27 Nov 2026 by the Phase 3 lane** | spec (like F1) | the pre-weld gate's rules (3.4), the dataset's truth labels for those levels |
| F14 | Fixed-line X reads in 0.05 mm steps, so the same cell or busbar shift is found or missed by luck of the placement — **fixed 30 Dec 2026**: the pallet sits 1° turned under the scanner | station design | cell and busbar position, cell yaw (1.9's 50 % %GRR; review G9) |
| F15 | A wholly missing foam pad passed: two neighbouring cells' edge bands together excused the gap — **fixed 30 Dec 2026** (one cell at a time) | detector (from F10h's fix) | `missing_pad` detection |
| F16 | A side-on wall sweep could spin freely in registration, up to 9.3°, and report a false "missing region" — **fixed 30 Dec 2026** (directions a view cannot hold keep the station pose) | detector | v4's arm false alarms (2 of 775) |

### F1 — Carrier seating vs busbar gap

**What it is.** A carrier sitting 0.16 mm high is in spec (carrier tolerance, assumed). It really
does lift the busbars it carries by 0.16 mm, which is past the 0.15 mm busbar-to-pad gap tolerance.
The detector measures both correctly. 5 of 10 in-spec `carrier_seating` cases are rejected for the
gap.

**To close.** Source both tolerances (D1, §3.7.9). If both hold, the carrier tolerance must be
tighter than the gap's; if not, one of them changes. It is a spec decision, not a fix.

**Decided 18 Nov 2026.** A carrier may not sit higher than the busbar gap it creates, so the carrier
tolerance is at most the gap tolerance: `carrier.dz_tol` 0.20 → 0.15 (still assumed, A; D1 can
change both). **Applied at the start of dataset 2, not now:** dataset levels are multiples of the
tolerance, so the change renames every `carrier_seating` case (0.16 → 0.12) and breaks dataset 1's
labels and its known cases. Dataset 2 re-keys the carrier known cases when it changes the config.
Until then, dataset 1's 5/10 in-spec carrier rejects are this contradiction, not the detector.

### F2 — Busbar 0 lifts on an in-spec shift

**What it is.** `pod/busbar_shift/L0_0.1_s0`: busbar 0 shifted dy −0.10 mm (pose tolerance ±0.2)
comes to rest at z +0.506 mm, tilted 4.8°, and at dy −0.163. It is resting on something along its
−Y edge (≈ y −63.6). E7's 1.5 mm slot relief should prevent this, so something else is in the way.
The detector reads `busbar_liftoff` 0.50, which is right for the generated part.

**To close.** In Fusion, check what is within 0.1–0.2 mm of busbar 0's −Y edge (carrier rib,
terminal window, wall). Then either add clearance or record the real limit.

**Found 18 Nov 2026 (in the exported meshes, not yet in Fusion).** It rests on the **carrier**: one
tab on the outer (−Y) wall of busbar 0's slot, 7.5 mm long, top at the carrier top (z 102.0, 1 mm
above the terminal tops). Every other slot wall of all five busbars clears its busbar by 1.50–1.55 mm
(E7's relief); this one by **0.05 mm**. A 0.1 mm −Y shift puts the busbar's edge on it.
- Module frame: x −31.75 to −24.25, y −66.0 to −63.55. That is between cells 4 and 5 (the 5th and
  6th from −X), under the 6-terminal series busbar, on the side-plate side of its slot.
- `busbar_carrier.stl` as exported (before `parts.py` turns it 90° about Z and centres it): x −66.0
  to −63.55, y +24.25 to +31.75, measured from the body's bounding-box centre, at its top face.
- Looks like the E7 relief cut missed one rib. **Fix in Fusion:** extend the relief past this tab,
  re-export `busbar_carrier.stl`. Expected effect: `pod/busbar_shift/L0_0.1_s0` false reject → pass
  (a BETTER in the known cases), nothing else, since no other busbar comes near it.
- The known-cases fingerprint now includes the module meshes (`known_cases/run.py`), so a re-export
  needs a known-cases pass like any code change.

**It reaches further than busbar shifts (29 Nov 2026, from the Phase 3 lane).** The weld
counterfactual (arm lane, `analysis/weld_counterfactual.py`: each of v3's 125 pre-weld cases with
damage, rebuilt through to post_weld from its `case.json`; results in MotoBat-arm
`data/decision/weld_counterfactual.json`) has **16 cases where busbar 0 settles tipped 72–85 mrad
(4.1–4.9°)**. Every other busbar in every case stays at ≤ 9 mrad. This is F2's 4.8°, and the list
includes F2's own case. The 16 cases come from five families: `fod` 6 (L0 0.05 s3, s4; L2 0.15 s0;
L3 0.25 s2, s4; L5 0.6 s4), `terminal_tilt` 6 (L1 s4, L2 s4, L4 s0, s2, L5 s0, L6 s2),
`busbar_shift` 2 (L0 0.1 s0, L6 0.6 s2), `reversed_polarity` 1 (L0 s2), `terminal_height` 1
(L1 0.08 s1). Any small upset under or beside busbar 0, including a 0.05 mm chip under the carrier
(carrier 0.88 mrad), is enough to put its edge on the 0.05 mm tab.
- The Phase 3 lane first called this a settle artifact. It isn't: the case list and the angle match F2.
- Until the tab is fixed, the Phase 3 credit leaves these 16 cases out (`decision_check.py`,
  `TIPPED_MRAD` 20). Expected effect of the Fusion fix: all 16 settle normally. That changes their
  seam counts and their post-weld labels, not only `busbar_shift` L0. Re-run the counterfactual after
  the re-export.

**Fixed 29 Dec 2026, on the exported files, not in Fusion.** The wall was a 7.5 × 1.5 × 1.0 mm block
(11.25 mm³) that touched busbar 0 (0.00 mm clearance, not the 0.05 above). The STEP exports before and
after E7 differ by 416.25 mm³ = 37 such blocks, and there are 38 walls: E7 missed one.
- Cut from `busbar_carrier.stl` and from the post-E7 STEP (`cad/module/busbar_carrier.step.step`),
  saved as `cad/module/busbar_carrier_f2.step`. 11.25 mm³ removed, nothing else changed; all 38 walls
  now clear by 1.5 mm. **The Fusion design still has the block**, and so does `module_assembled.stl`
  (reference only). A re-export would bring it back;
  `test_module.py::test_every_carrier_slot_wall_clears_its_busbar` catches that.
- The 16 tipped cases, rebuilt to pre_weld: busbar 0 now sits like the other four in 15, and in
  `reversed_polarity` L0_1_s2 all five tilt together (48.5 mrad, the reversed cell).
- In the dataset itself only two cases change, `busbar_shift` L0_0.1_s0 and L6_0.6_s2: the other 14 are
  scanned at pre_busbar, before any busbar is fitted. L0_0.1_s0 goes from NOK to OK on both setups.
- Phase 3 lane: rerun the weld counterfactual once this merges.

### F3 — Narrow beads read about 1.4× in width change

**What it is.** The sensor model's flank sampling makes a narrower bead read narrower still, so
in-spec ×0.84 beads can be rejected (2 of 10 in-spec `width_deviation`). An area/crown estimate
was tried (`width_change_area`, kept in the reports): it reads narrow beads better, but reads
+0.03 to +0.05 on clean beads and a −0.1 mm crown as +0.07 width. Kept the edge measure.

**To close.** A decision: accept and state it, or revisit with the welding follow-up
(`welding_followup.md`), which judges beads against their expected shape.

**Accepted 18 Nov 2026.** Stated as a sensor-model limit: about 2 in 10 in-spec ×0.84 beads are
rejected for width. Revisited only with the welding follow-up.

**Superseded 30 Dec 2026 by F17:** it was the edge measure, not the sensor.

### F4 — Weld bow noise reaches its tolerance

**What it is.** On untouched seams the bow (sagitta) reading has p99.9 ≈ 0.098–0.106 mm against
`arc_tol` 0.10. The single false alarm in the 775-case fixed run was one of those (0.1009).

**To close.** A decision: accept about 1 per 1000 modules, smooth the bow measure, or source a
real seam limit (ISO 13919-2, §3.7.9).

**Accepted 18 Nov 2026.** About 1 false alarm per 1000 modules from the bow measure, stated with the
false-alarm rate. Reopen when a real seam limit is sourced (ISO 13919-2) or if dataset 2's realism
raises it.

### F5 — The arm column runs on one core

**What it is.** An arm case takes ~115 s before welding and ~260–290 s after: the bead geometry
roughly doubles every step. From the per-case `timings_s` in `arm.report.json` (welded module):
golden render ~100 s, residual ~70 s, measure ~35 s, align ~20 s, scan ~45 s. About 85% of the
wall time is the main thread (11 Nov: 356 CPU-min against ~38 per helper thread). Only the ray
casting uses the 32 threads, and the GPU (RTX 4060, 8 GB; torch+CUDA in the venv) sits idle. A full
arm column is ~1.5 days, so every detector change costs that again.

**What will not work.** Two arm jobs at once: one peaks at 8.4 GB RSS (10.7 GB with page cache) on a
16 GB machine. They would also share `_spill/` if they ever took the same case: that SIGBUS'd on 11 Nov.

**To do, after the 1.7 run (never mid-run: half a column from changed code is a mixed dataset).**
1. Profile one welded case (cProfile or `py-spy`; py-spy needs sudo on a live PID, ptrace_scope 1).
2. Run the 12 captures in parallel. They are independent through golden, align, measure and
   residual; a thread pool keeps one copy of the scene if the hot loops release the GIL.
3. Vectorise what the profile shows is Python-level looping in `detect.py`.
4. Optionally put the nearest-point and residual work on the GPU. It is float32, so it is not
   bit-identical: that is a full rerun of both columns, not a patch.

**Done when.** A sample of finished cases (both setups, every stage) reruns to identical
`score.json` and `report.json` apart from `timings_s` and `seconds`, and the welded arm case time
is measured again. For step 4: the 1.8/1.9 numbers are recomputed and unchanged within their intervals.

**First pass, done 12 Nov 2026.**
- **What changed.** `scan.line_scan` runs its profile chunks on a thread pool (`DEFECTGEN_THREADS`, default 8;
  the gain levels off at about 4). Each chunk keeps its own drop counts, merged in chunk order. The Open3D
  scene sits behind a lock, and Open3D threads it itself. The default chunk went from 400 to 100 profiles, so
  memory stays bounded; results don't depend on chunking (`test_scans_are_reproducible...`).
  `detect.Reference._cast` gathers two pose columns per point instead of a 4×4 copy (1.5 GB per 12 M-point
  sweep). Profiling showed that 166 of 293 s in a welded arm case was the line-sensor model's numpy, run
  for the scan and for every golden recast. Ray tracing itself was 4.5 s.
- **Speed.** Welded arm case 281–306 → 141–175 s. Pre-weld arm 110–118 → 69–91 s. Fixed 21–26 → 13–18 s.
  Peak RSS 8.4 → 8.0 GB.
- **Proof it changes no data.** Threaded vs serial sweeps on the welded module and every post-weld arm
  sweep plus the fixed pass: bit-identical, including drop counts and their key order. Eleven finished cases
  (pod at all three stages, clean post-weld, one GRR trial; both setups) rerun to identical `score.json`, and
  every report number within 1e-9. The largest difference was 3e-14, the same as rerunning the unchanged
  code, which isn't bit-reproducible: threaded reductions in Open3D/BLAS. New test:
  `test_threaded_sweep_is_identical_to_serial`. 179 tests pass.
- **Left for later.** The detector's own numpy (measure, fits, residual regions: ~95 s of a welded arm case)
  still runs on one core. Running captures in parallel would hold several 12 M-point captures at once. Not
  worth it at 16 GB for now. GPU: step 4 above, unchanged.

### F6 — The arm column measured a flawed arm plan

**What it was.** The first finished arm column (12 Nov 2026) beat the fixed station on cell and busbar pose
and weld arcs, but debris recall was 60 %, 10/10 in-spec reinforcement and 9/10 in-spec width welds were
rejected, and wall dents were found 12/20. None of these is a property of an arm. Each is a fault in the
plan or the detector, and the first run is what found them. It is archived as the "before" (`data/coverage_v1/`,
the first `data/dataset/`).

**Causes and fixes.**
1. *Coverage promised too much* (plan §4B.6). The FOD class used D = 1.0 mm for 0.4–0.6 mm particles, so a
   centre strip no sweep resolved counted as covered. Handling damage was judged with snapshot points too
   noisy for 0.1 mm dents. Fix: FOD D = 0.5; a class may set `noise_D` apart from its spacing D
   (handling damage: 0.1), `coverage.yaml`.
2. *Fast wall sweeps.* With the noise rule fixed, the plan grew to 92–105 s per stage. Each sweep now
   also has a 200 mm/s variant at the same 1 kHz (0.2 mm pitch). A sweep counts for a class only if its
   pitch ≤ D/2, so fast sweeps serve the walls (D = 2) and never cell or busbar pose (D = 0.2). Final
   plan: 15 / 13 / 15 captures, 51 / 46 / 63 s.
3. *Misregistration on steep surfaces.* The residual threshold assumed only noise, but X/Y/yaw come from
   the housing datum, good to half a sample. A surface moved sideways by d reads d·|n_h|/|n·a| along the
   ray. That is zero on a level top, d on a wall seen side-on (3,592 false regions from the side-on
   sweeps), and ~3 d on a cap's recess wall seen edge-on by a close-up snapshot (2 false regions).
   `tau ≥ misreg × that gain`, with the normal taken from the golden grid, steepest face at a crease
   (`detect.sideways_gain`). Tests: `test_sideways_gain_...`, `test_a_steep_face_moved_...`.
4. *In-spec welds read as defects.* The as-measured reference moves beads but does not reshape them, so
   an in-spec crown or width change stayed as residual. Residuals inside a judged seam's footprint now
   count as explained. Cost: spatter landing on a bead goes unreported. Reshaping the reference bead
   is in status_update's "Deferred to refine".

**Proof.** Clean modules through the final plan, every stage, placed exactly and with fixture error
(`python -m defectgen.regress arm`): 0 findings in 6/6. Before fix 3's second form: 2 false findings.
Every-class sensitivity through the arm: see the 1.7 rerun entry in status_update.

**Done when.** Both columns are rerun on this detector (fixed too: it shares the detector) and the
1.8/1.9/1.10 numbers are recomputed.

### F7 — The v2 rerun's arm false alarms: a bulge it did not expect, and dim rays

**What it was.** Paused at arm pod 127/565 (13 Nov 2026, 11:56). The fixed column had finished and
matched v1 case for case. The arm column had 1,126 false-alarm *regions*. They came from 9 modules with
a bulge (1,119 regions) and 4 separate noise events (7 regions, over clean, GRR and pod). Per module that is about 4 %, against ≤ 0.39 % for the fixed station. A per-region count overstates
it, since one bulge broke into 489 regions; the per-module rate is what a line feels.

**Causes and fixes.**
1. *A cell pushes the side plate out; the reference did not.* The generator bulges a 1.5 mm side plate
   outward wherever a shifted cell stands proud of it (`settle._bulge_side_plates`), which is physical. The
   detector's "module as measured" moved the measured cell but did not re-apply the bulge. An in-spec
   cell 0.09 mm toward a plate left a ~0.1 mm bulge as residual, about one threshold deep, so noise cut it
   into hundreds of 6–9-ray "fod" regions. Only the new side-on fast sweep (`sweep_x_y∓75.5_r±60_fast`) looks
   straight at the plates. v1's arm saw them only obliquely; 2 of its 8 false alarms sat on the side plate beside a shifted cell. Out of
   spec, the cell's own finding absorbed the regions, which is why only in-spec and near-tolerance
   shifts showed it. Fix: `Reference.as_measured_scene` re-applies the bulge for measured cell motion.
   Test: `test_the_module_as_measured_bulges_the_side_plate_a_measured_cell_pushes`. Worst case
   (`cell_shift L0_0.1_s0`): 489 → 0, measurement unchanged (0.1025).
2. *One noise figure per material, but dim rays are noisier.* Sensor noise scales with returned signal
   (shot noise). Polished aluminium seen away from its mirror angle returns little. In one snapshot, cap
   rays ran from σ 0.028 mm (bright) to 0.073 mm (signal < 0.1), against the material-wide 0.033 the
   threshold used. 5σ was about 2σ on the dim patches, so noise alone made 6-ray regions. Fix: per
   capture and material, fit σ² = a² + b²/signal to signal-binned robust σ (`detect.noise_vs_signal`,
   `residual.noise_bin_rays` = 2000) and threshold each ray at k·σ(signal). This only ever raises the
   threshold; the material σ stays the lower bound. Real sensors return the signal (Zivid SNR, Keyence
   intensity), so this needs nothing a station lacks. Test: `test_noise_follows_the_returned_signal_...`.
   The three cases that reproduced it: 1 → 0 each.

**Why the gates missed it.** The pre-launch arm gate ran `single` (one defect above tolerance) and
clean modules, and `subtol` only on the fixed setup. Its only cell shift was 0.36 mm, out of spec, so
the cell's finding absorbed the bulge. The v3 gates add `subtol` and `fixture` on the arm, and the L0–L2
(in-spec to just-out) seed-0 case of every tolerance family, every level of FOD, damage and spatter, and
the binary classes, on both setups: `data/gates_v3.sh`, logs `data/regress_logs/*_v3.log`.

**Done when.** The gates show no lost detections against v2 and no false alarms. Then both columns are
rerun on this detector (v2 archived to `data/dataset_plan_v2`).

### F8 — F7's dim-ray threshold lost spatter drops: evidence spread over a region

**What it is.** The F7 gate on the fixed setup found 59 of 61 targeted cases unchanged. The other two,
`spatter L3_0.15_s0` and `L4_0.2_s0`, went from *partial* (as in v1 and v2) to *miss*. The drops sat on
copper, and their rays came back dim (signal 0.02–0.03, against ~0.96 around them). F7's noise fit raised
the threshold there from 0.050 to 0.10–0.12 mm. L3's drop kept 5 rays over it, one short of `min_points`
(6); L4's four drops kept only 2–3 each, though 6–8 of their rays were over 3σ, in compact 3 × 3 to
2 × 5 blobs. With the fit off, both cases return to *partial*.

**Which threshold was right.** The simulator's noise on those rays is ~0.044 mm (σ grows as
√(0.5/signal) below 0.5). So v2's 0.050 was ~1σ there and its finds were luck, and F7's threshold is the
honest one. The drops *are* there, though: each ray is only 2–5σ, but six to eight of them together are
~10σ. A test that judges each ray alone throws that away.

**First form, withdrawn: grow over any weak area** (13 Nov). After the strict pass, any connected group
of rays over 3σ holding one ray over 5σ was judged as a region. The arm regression then raised 2 "fod"
false alarms on a clean module under the stress fixture error, in one close-up snapshot. Both were
**one-ray-wide lines** (0.04 × 1.5–1.8 mm) along the top of the foam pad between cells 5 and 6, built
from single strong rays (1, and 2 + 1 + 1) chained by weak ones. A 0.15 mm shift slides the pad/can
boundary between rays, so those were slivers of an edge, not objects. Two holes let them through: growth
connected separate pieces, and the thinness filter only rejects lines of 7.5 rays or more. The noise-only
arithmetic used to justify it (~10⁻¹⁰ per capture) assumed independent rays. Every false alarm so far
has been spatially correlated structure, which is exactly what adding up neighbours collects.

**Second form, withdrawn: complete a 4–5-ray core with one ring.** It removed the foam lines and brought
L3 back, but L4's drops have 2–3 strong rays, so L4 stayed a miss.

**Fix: a small compact group is a region on its summed evidence** (`detect.residuals`; `residual.k_grow`
3, `grow_strong_min` 2, `grow_max_points` 16, `grow_aspect` 2.5, `grow_fill` 0.5). After the strict
pass, a connected group of rays over the weak threshold (3σ, and every misregistration allowance: those
are bounds, not noise) is judged as a region by the same filters if it is:
- **small:** at most 16 rays. Large weak areas are where a systematic offset under threshold would hide,
  and the strict pass keeps large things.
- **compact:** two or more rays across both ways, its box no more than 2.5 × as long as it is wide, and
  at least half full. A line or a chain fails.
- **backed:** at least 2 of its rays over the full 5σ threshold.
- **off every edge:** no ray in the step band, and every ray returned.
- **clear:** of any region kept, and of any strict piece that was rejected for its *shape*
  (6 or more rays), which growth must not overturn.

Classification's fraction tests (near an edge, near an outline, explained) are judged on its strong
rays as well, so weak rays cannot dilute them. Every region the strict pass keeps is unchanged.
`stats["regions_grown"]` counts the added regions per capture. Tests:
`test_a_small_compact_group_is_a_region_on_its_summed_evidence`,
`test_summed_evidence_never_makes_lines_chains_or_big_areas` (line, chain, one strong ray, big area),
`test_summed_evidence_stays_off_edges`. Results:
- fixed spatter L3 / L4 / L5: *partial* / *partial* / *partial*, 0 false alarms (v1 and v2 had the same);
- the foam case: 0 regions grown, 0 false alarms;
- three new ~5σ stress fixture errors (`regress fixtures`), fixed pre-busbar: 0 false alarms.

**Done when.** The proof run (`data/overnight_f8.sh`) passes: the stress known cases, then the null
sweep (every clean, in-spec and below-detectable case, both setups) with no false alarm, then every
known case.

**Why this keeps happening, and the guard (13 Nov 2026).** Each fix moves the trade-off between
finding defects and raising false alarms. F7 raised a threshold to kill false alarms and cost a
real find, so a fix has to be checked against every past failure, not only its own. Two more reasons,
found on 13–14 Nov:
1. **The checks tried one draw of the nuisance variables.** Every regression case with a fixture error
   used the same 0.15 / −0.10 / 0.03 mm, 0.05° offset, and the targeted cases were all seed 0. The dataset
   draws its own fixture error per scan (σ 0.03 mm, 0.01°), and in-spec part motions, and finds the
   corners the checks never visited.
2. **Fixes were justified with noise-only arithmetic.** Every false alarm so far was correlated structure.

The checks were rebuilt by hand for each fix and compared by eye. They are now a committed list,
`defectgen/known_cases/cases.yaml`: 243 cases (dataset cases and `regress` group cases), each with its
accepted result and the fix-list item it came from. `run.py` judges them PASS / BETTER / FAIL, refuses to
compute without a memory cap, and `--judge-only` judges existing results without computing. A full pass
records a fingerprint of the detector's code and configs, and `data/chain_v3.sh` and
`cloud/run_remote.sh` refuse to start without a pass for the code as it is. Tested on old results:
v3-without-F8 fails exactly the 2 spatter cases, and v2 fails 12 of the 13 F7 cases. The nuisance draws
are covered two ways: `regress fixtures` adds three more ~5σ fixture errors in other directions, and
the proof run's null sweep covers the realistic draws across 200 modules per setup.

### F9 — An arm cell placed from one terminal: a yaw step on a lever arm

**What it is.** The arm's 0.05 mm handling-damage case (`handling_damage L1_0.05_s0`) had false alarms
in every run: 4 in v1, 1 in v3. The v3 one is a 3.9 mm² "dent" on cell 0's wrap, 31 × 32 rays, seen by
the end-on fast sweep (`sweep_y_x-172.375_r-60_fast`). It is uniformly 0.119 mm deep (5–95 %:
0.116–0.124), while the same material around it reads 0.000 ± 0.009. The injected dent is elsewhere, on
the side plate.

**Cause.** The module as measured had moved cell 0 by dx −0.103 mm and yaw −0.082°, and cell 2 by −0.098
mm and −0.077°. Neither had moved. Each arm sweep sees one terminal row (y = ±57.5), so every arm cell was
placed from **one** terminal:
- **A quantised yaw.** A pad's yaw is known only to a sample step over its length:
  0.025 mm / 17.5 mm = 0.082°. That's the yaw those cells got. It's also why the arm's cell yaw read
  0 below ~0.1° in v2.
- **A lever arm.** Pivoted about a pad 57.5 mm from the cell's centre, that step moves the centre
  ~0.08 mm. The "resolved" test (more than half a sample) passed it, the model moved the cell, and the
  real, unmoved cell then read 0.12 mm off. That is just past the 0.1155 mm sideways allowance on that
  oblique facet.

**Fix** (`detect._terminals_and_cells`). When the capture chosen for a cell saw only one terminal, and
both terminals were seen by captures that each registered X, Y and yaw, the cell is fitted on both
terminals (`rigid_2d`). Both arm sweeps register to the same load datum, so both are in the module's
frame to half a sample. Two pads 115 mm apart give yaw to ~0.01°, with no lever arm, and the
"resolved" test uses the coarser capture's spacing. The fixed pass sees both terminals in one capture,
so it is unchanged. The arm's cell yaw and position measurements improve as a side effect.

**Done when.** `handling_damage L1_0.05_s0` on the arm has no false alarm (known case, now accepted at
0), and the proof run passes. The arm cell cases (cell_shift, cell_yaw, the F7 modules) in the stress
known cases must not get worse.

### F10 — What dataset 1 (v3) showed, 15–16 Nov 2026

v3 is dataset 1: what Phases 2 and 3 use. These are left **unfixed in it on purpose**: changing the
detector mid-run breaks the code fingerprint. They are fixed after v3, re-checked on the affected
families only, and the cases below become known cases, so v4 (realism, cloud) starts from a detector
that has already passed them. Numbers are hits / modules; a module still rejected for the wrong reason
is called out, because for the line it is a catch but for POD it is a miss. Paths are under
`data/dataset/`.

**Ideal-world caveat for v4.** Every number here is on noise-free robot poses and the assumed sensor
model. v4 adds realism one factor at a time; each item below should be rechecked after each factor,
because realism usually makes these worse, not better.

| # | What | Where | Effect | Suspected cause (unconfirmed) |
|---|---|---|---|---|
| a | **FOD 0.4 mm escapes**: 2/5, while 0.25 mm and 0.6 mm are 5/5. s2, s3, s4 found *nothing*; module passed | `pod/fod/L4_0.4_s{2,3,4}` (particles at x 70.3, 90.2, −44.9; z 95.4, 93.4) | **real escapes** (worst item) | not size: the bigger particle is found. Placement: where those particles sit (cell-top foam, between pads) relative to the arm views, or the raised-region filters (`max_aspect`, `edge_band`, `blob_max_area`) **Fixed 16 Nov, confirmed 17 Nov** (`data/check_f10.sh`: arm FOD 15/15). Cause: the graze tests counted grid cells on an anisotropic sweep grid, and the particle bridged the cap recess; both now apply only to lines in mm or regions on an edge. Found at 0.78–0.79 mm. |
| b | **False FOD on foam**: 6 points, 0.56 mm², 0.26 mm high at [27.2, −46.4, 95.1] | `pod/handling_damage/L2_0.1_s4` (the injected dent was found) | 1 false alarm in ~970 arm modules (incl. the 400-module null sweep) | exactly at `residual.min_points: 6`. Raise the floor for raised regions on foam, or require an area/evidence margin over it **Fixed 18 Nov, confirmed 19 Nov** (`data/check_fixlist.sh`: arm 0 false alarms in 277). Not foam as such: a line 6 rays long and one ray thick (0.08 × 1.45 mm), on cell 6's cap / foam boundary, which sits level, so no step edge marks it. The graze test only judged lines ≥ 7.5 rays long; a line in mm one ray thick is now a graze at any length. Rerun: fa 0, the dent still found, FOD 0.25 / 0.4 still hit. Known case lowered to fa 0. |
| c | **Cap dent called `anomaly`**: handling damage 0.4 mm on the cell cap | `pod/handling_damage/L4_0.4_s{2,3}` | NOK, wrong class (3/5 counted) | the cap's classification rule; 0.2 and 0.8 mm are classed right **Fixed 16 Nov, confirmed 17 Nov** (arm handling damage 19/20, the miss is the L2 one below): a small region whose returned rays read a depth is a dent. Only these two findings in all of dataset 1 change. |
| d | **Reinforcement 0.3 mm called `missing_weld`** (twice per module), **on both setups, same seeds** | `pod/reinforcement/L6_0.3_s{2,3}` | NOK, wrong class (3/5 each) | not the views: the same two generated beads fail on the line scan too. A tall crown on those stitches fails the seam fit and reads as no bead, or the generator makes an odd bead there; check the generated mesh first. 0.13–0.2 mm are right **Not a detector fault, stated**: the two seeds draw −0.3 mm on a 0.3 mm crown, a flush weld. Height cannot tell flush from no weld (§4B.6 already says so; heat tint can, `welding_followup.md`). |
| e | **Spatter partly found**: L3 1/5, L4 3/5, L5 0/5 complete; every module still NOK | `pod/spatter/L{3,4,5}_*` | rejected, but drop count low | F8's region rule on arm geometry; check which drops are lost (shadowed by the bead? outside the weld sweep?) **Stated**: module decision 100 % (arm) / 87 % (fixed); complete recall is what the bead band costs. |
| f | **In-spec weld arc over-read**: 0.08 read 0.107 / 0.114 against 0.1 | `pod/weld_arc/L1_0.08_s{3,4}` | 2 false rejects | ~+0.03 bias on arm arc measure; compare with `validate pr` **Stated**: arc read noise σ ≈ 19 µm arm, 28 µm fixed, against a 0.1 mm tolerance. |
| g | **In-spec cell X over-read on GRR**: true 0.167 read 0.2003 | `grr/.../cell_position_p7_l0_t{0,1}` | 2 false rejects | ~+0.034 at that part; the 1.9 %GRR result on v3 says whether this is bias or spread **Stated**: 1.9 measures it (arm cell X %GRR 27 %). |
| i | **Fixed: weld arc under-read at 0.13**: read −0.077 / −0.096 against 0.1, 3/5 (0.11 was 4/5) | `pod/weld_arc/L3_0.13_s{0,3}` | 2 escapes; also an in-spec 0.08 read 0.119 (s2): spread both ways | arc measure noise on the line scan's sampling, σ ≈ 28 (`pr` reading error); arm σ 19 **Stated**: as f, fixed. |
| j | **Fixed: 2 spatter modules with no drop found**, 0.15 mm | `pod/spatter/L3_0.15_s{1,2}` | real escapes (complete recall 7 %; the rest partial) | the bead band (§4B.4): drops on or beside the bead are not looked at; arm finds every module **Stated**: the bead band (§4B.4), a design choice. |
| — | Fixed, known: cell shift 0.22 read 0.18–0.19 (3/5 missed), cell yaw reads in 0.025° steps, an in-spec 0.16 read 0.2001 | `pod/cell_shift/L2_*`, `pod/cell_yaw/*` | 1.9: cell X %GRR 50 % | the line scan's 0.1 mm pitch (§4B.4, 1.9); not a detector bug, a sensor-class result |
| h | **Wrong-class false alarm, not counted**: `handling_damage` 0.98 mm "missing region on aluminium_cap" on a cell-position GRR part | `grr/.../cell_position_p2_l{0,1}_t{0,1}` (all 4: repeatable) | module NOK; **scorer reports `pass`, `false_alarms` 0** | detector: a shifted cell exposes/hides part of the cap as missing data. Scorer: a finding of a class other than the case's is not counted as a false alarm (same for F1/F2 below). Fix the scorer first, then recount every tier **Fixed 16 Nov**: `validate pr` lists GRR parts with a wrong-class finding and the in-spec GRR decision. **Detector side fixed 18 Nov, confirmed 19 Nov** (all 4 trials pass with no finding; arm GRR cell parts 0/5 rejected). The cell is measured to 5 µm (−0.162 vs −0.167), and noise-free the module as measured matches the real one ray for ray. The finding is one grid row of a snapshot (0.49 mm spacing), the last cap row before the foam, 0.45–0.98 mm deep and dim (signal 0.13 against 0.85). The cap and the foam beside it are both at z 95, so the step band does not see the shoulder and gap between them, and under that capture's 0.25 mm misregistration the row lands on the shoulder. Measured terminals and busbars had outline bands; measured cells had none. Now a cell detection moved gets one: edge band + its own motion. Unmoved cells get none, so cap-edge FOD keeps its sensitivity. The short-line graze rule (b) also catches it. Rerun: 2 of the 4 trials OK with no finding. Known cases added for all 4, with a new `other: 0` limit on wrong-class findings. |
| k | **1000 mm standoff finds nothing at all** (1.11 sweep): 0 residual regions per capture although noise is 4× (noise ×4 at 500 mm gives 2842 false alarms); FOD 0.4 mm 2/3. Seams and busbar positions are reported uncovered, yet spatter and weld cases score `miss`, not `not_covered` | `data/sensitivity/standoff_1000/pod/*` (`residual.regions: 0`, `misregistration_mm: 0.1`, datum "housing tops only") | a sensor that is blind looks clean: 0 false alarms | the residual pass when the datum falls back to the fixture pose (misregistration 0.1 widens the step band?), and the scorer not passing the report's `uncovered` through for region classes. **Fixed 18 Nov (scorer); detector right.** Not blind: every 1000 mm module is `NOK` or `INCOMPLETE`, none `OK`. The datum falls back to the fixture pose (strip outlines need finer than 0.14 mm), so misregistration is 0.1 mm, not 0.05, and slope residuals within that reach are discounted. At the same σ (0.067) with the strip datum, the welded stage had 112 regions; here none. That is the allowance doing its job, not a lost pass. The scorer read only the station's design coverage; it now also reads the report's own `uncovered` (`dataset.unmeasured`), so a target on an unmeasured seam, cell or busbar is `not_covered`. Dataset 1 rescored in memory: no outcome changes. Sensitivity folders rescored: 24 cases at 1000 mm and the pitch 0.2 setting's cell pose and welds become `not_covered` ("n.m." in `summary.md`). Spatter and FOD stay misses: below a 4× noise floor |
| — | Known, not new: carrier 0.16 lifts busbars (5/5 in-spec NOK), busbar 0 lifts on an in-spec 0.1 shift | `pod/carrier_seating/L1_0.16_*`, `pod/busbar_shift/L0_0.1_s0` | as F1, F2 | spec / CAD, not detector |
| — | Expected: the smallest level (L2) of short_weld 0/5, reinforcement 1/5, weld_arc 2/5, weld_path_drift 2/5, cell_yaw 4/5, handling_damage 4/5 | `pod/*/L2_*` | where the POD curve starts | not a defect: these set a90/95 (1.10) |

Clean: busbar liftoff/shift, carrier, cell shift, seams, width, terminal height/tilt, missing
parts and reversed polarity are all 5/5 at every level on the arm.

**Order.** h (scorer) first: until it counts wrong-class findings in `grr`, the false-alarm rate is
understated (`validate pr` already counts them in `pod` as "other"). Then a, d, b, c, j, e, f/g/i.

**Done when.** Each item's cases above are known cases with the fixed result accepted, the null sweep
still has 0 false alarms, and the affected families' POD rows are rerun. For v4: the v4 plan lists
F10 and rechecks a, b, e and h after each realism factor.

### F11 — v4's arm column: 2.9's minimum-time plan, scored with the fixed pass (requested 26 Nov 2026)

**Where this comes from.** Task 2.9 (arm lane, `feature/hc10dt_gazebo`) re-picked each stage's views
from 1.5's candidates by an exact minimum-time cover: only views base A can fly, sweeps at 50 / 100 /
200 mm/s, and, the part that needs Phase 1, **the fixed line-scan's covered patches counted as done**,
so the arm only fills what the fixed pass misses. The user chose the plan that gives up **one point of
coverage per class** against v3 (`s1`), **provided it detects as well** as the plan that keeps v3's
coverage (`s0`). Planned cycles at base A (2.7): v3's plan 61.7 / 56.5 / 76.2 s (pre-busbar / pre-weld
/ post-weld); `s0` 46.9 / 35.9 / 64.4; **`s1` 36.6 / 32.5 / 52.1** with 11 / 8 / 12 views. v4 runs on
Vultr later; nothing in Phases 2–3 waits on it (they use v3 as built).

**The plan files** (arm lane, gitignored data; copy them across with the dataset):
`data/plan29/s1/arm_fixed/<stage>.plan.json` (and `s0/arm_fixed` for the comparison), same format as
1.5's `data/coverage/<stage>.plan.json`. Sweeps flown faster than 50 mm/s carry `speed_mm_s`,
`rate_hz` and `pitch_mm` exactly as 1.5's `_fast` sweeps do, so `scan_setup` already flies them.
Beside each: `<stage>.patches.npz` in 1.5's format with keys `required`, `fixed`, `arm` (this plan
alone) and **`fixed+arm`** (either), written by `inspection_plan.py patches`; its coverage matches the
plan's to the decimal.

**What `defectgen` needs (Phase 1 code, not done here):**

1. **A `fixed+arm` setup** in `dataset.py`: `SETUPS = ["fixed", "arm", "fixed+arm"]`, the `--setups`
   choices, and in `scan_setup` the fixed capture (exactly the `fixed` branch) followed by the arm
   plan's captures, all into one `detect()` call. Detection already fuses any number of captures;
   this only adds one more of a different sensor. Scored like the others; `SetupCoverage.seen` reads
   the `fixed+arm` key of the plan folder's `patches.npz`.
2. **A plan-folder option**: `view_plan(stage, root)` and `SetupCoverage(folder)` are hard-wired to
   `data/coverage`. Add a `plans:` key to `configs/dataset.yaml` (default `data/coverage`) and a
   `--plans DIR` flag, used by the `arm` and `fixed+arm` setups, and record the folder in each case's
   fingerprint so a v3 case and a v4 case are never mixed in a resume.
3. Keep `arm` (alone, 1.5's plan or any `--plans`) for continuity with v3.

**Acceptance: "one point under, as long as it performs the same" (user, 26 Nov).**

- Run v4's must-find POD families on `fixed+arm` with `s1`. On the classes whose coverage `s1`
  lowered the most, run the same cases with `s0`: handling damage (pre-busbar −0.8, post-weld −0.4
  points), spatter (−0.8), weld seam (−0.5), FOD (pre-busbar −0.7, pre-weld −0.9), carrier seating
  (pre-weld −1.0).
- `s1` is accepted if, per class, its recall is not lower than `s0`'s beyond binomial noise at the
  case counts used, its not-covered count does not rise beyond the coverage it gave up, and its false
  alarms (null sweep) are not higher. Otherwise v4 uses `s0` (3–12 s slower per stage: pre-busbar and
  pre-weld still inside the 59 s takt, post-weld 5 s over).
- A local first check (26 Nov, arm lane, `scan_view_plan.py --variant`, the weld-defect test module
  with two wall dents, all three stages, fixed capture included): **`s1` and `s0` gave the same
  verdict on every label** (pre-busbar 2/2, pre-weld 3/3, post-weld 36/45; v3's arm alone 33/45),
  0 false alarms. One module: a smoke test, not POD.

**Done, first pass (13 Dec 2026, branch `fixlist/1_X`).**
- `dataset.py`: `SETUPS = ["fixed", "arm", "fixed+arm"]`. `scan_setup("fixed+arm")` is the fixed
  capture followed by the arm plan's captures, with the same calls and seeds as each setup alone,
  on one placement (one fixture draw), into one `detect()`. Same as the 26 Nov smoke test's
  `--variant ... 1`.
- Plan folder: `--plans DIR` and dataset.yaml `plans:` (default `data/coverage`). Each `arm` /
  `fixed+arm` score stores `plan: {folder, sha}` (a hash of the stage's `plan.json`). A resume that
  meets a score from another plan, or from a changed plan file, stops with an error instead of
  mixing the two (scores without a stamp count as 1.5's plan). `--rescore` reads each case's own
  patch map. A 1.5 patch map without a `fixed+arm` key gets `fixed | arm`.
- 2.9's `patches.npz` match `data/coverage`'s `fixed`, `required` and centroids exactly, so one
  `--plans` folder scores every setup.
- Acceptance: `python -m defectgen.plan_accept --s1 <root> --s0 <root>`. Per class: exact
  one-sided McNemar on the paired hit/miss cases (α 0.05); `not_covered` rise ≤ the 95th
  percentile of Binomial(N, Δcoverage), where Δ is area-weighted from the two `patches.npz`;
  false alarms + false rejects of s1 ≤ s0's. It reproduces 2.9's coverage given up: FOD 0.66,
  handling damage 0.83, carrier 0.96, spatter 0.81, seams 0.50 points.
- `validate --setup fixed+arm`. Tests: 3 in `test_dataset.py`, 3 in `test_plan_accept.py`.
- Smoke (`pod/fod/L3_0.25_s0`, `--setups fixed fixed+arm --plans data/plan29/s1/arm_fixed`): both
  `hit`, 0 false alarms; `fixed+arm` = 12 captures (fixed + s1's 11 pre-busbar views),
  registered once from the fixed pass; 163 s against 24 s for fixed alone.
- Plan files copied to `data/plan29/{s0,s1}/arm_fixed` here (gitignored).
- **Still to do for v4:** a known-cases pass (the fingerprint covers `dataset.py` and the yaml).
  The cloud scripts still run `arm` and `fixed` from `data/coverage` and don't push `data/plan29`.

**Not in scope here:** the realism factors themselves (F10's v4 caveat still applies), and robot pose
error (Deferred table).

**Cycle times changed, plan files did not (29 Nov 2026, Phase 3 refine group 4).** On the line, the
HC10DT's transits between views are now held inside ±0.9 m of its stop. These are range limits in
the planning scene (`view_reach.py --band 0.9`) that the robot's safety unit would also enforce.
Before this, OMPL swung the arm out to 1.29 m and that set the station spacing. With the band,
`s1` flies in **38.1 / 34.4 / 53.7 s** (was 36.6 / 32.5 / 52.1), measured on the line run. Only the
transits were re-planned. The views, sweeps and `patches.npz` above are unchanged, so nothing
in this item's `defectgen` work changes.

### F12 — A part resting on a FOD chip does not inherit the `fod` cause (found 27 Nov 2026)

**What it is.** `settle.py` adds support particles (FOD chips) to the surface parts settle on
(`_supports`, line ~100). When a part moves, `_inherit` (line ~449) gives it the causes of
whatever it now touches, but it only walks `plan.placements`, so it never looks at a particle. A
carrier tipped by a chip under it, and the busbars that follow the carrier, therefore carry no
cause. `weld._cause` then labels the bad seams `unattributed`. In the weld counterfactual, every bad
seam of every `fod` case is `unattributed`.

**Effect.** Labels only. Detection, POD and false alarms are untouched. What it breaks is the credit
for a pre-weld FOD reject: Phase 3's `decision_check.py --credit` can't say which defect a prevented
seam came from.

**To close.** In `_inherit`, also check each support particle the contacts touch: the same
`AxisCaster(...).extreme(contacts, highest=True)` test against `particle_mesh(p)`. Add the
particle's class (`fod`) to `mine`. One test: a chip under the carrier gives the carrier's busbars'
seams the cause `fod`. Labels change, so this needs a known-cases pass (code fingerprint).
**Untouched in the Phase 3 lane:** `defectgen/` is this lane's.

**Fixed 19 Dec 2026 (branch `fixlist/1_X`).** `_inherit` now also checks every support particle
(FOD, debris) the contacts touch, with the same top-surface test, and adds the class of the defect
that made it (`Target.particle`), so a debris chip gives `busbar_liftoff` and a FOD chip gives `fod`.
Checked on `pod/fod/L1_0.1_s2` rebuilt to post_weld: the carrier, CMC and all five busbars inherit
`fod`; seam causes went from 48 `unattributed` to 48 `fod`. Test:
`test_module.py::test_a_part_tipped_by_a_fod_chip_inherits_fod`; 195 tests pass. Labels only, so no
detection changes, but it changes the code fingerprint: covered by the known-cases pass before v4.
Phase 3 lane: rerun the weld counterfactual / `decision_check.py --credit` after this merges.

### F13 — Two more limits that are in spec but still give bad welds (found 27 Nov 2026)

**What it is.** These are the same kind of contradiction as F1, found by the same weld
counterfactual. A part pose the spec calls acceptable still leaves seams past `weld_gap_ok` once
the module is welded. Cases where busbar 0 tipped (F2) are left out of the counts below.
- **Terminal tilt 0.248° (L1, in spec):** 6 and 14 bad seams (`terminal_tilt` L1_0.248 s0, s2).
- **FOD 0.10–0.15 mm (don't care: below the size the detector is asked to find):** 16–28 bad seams
  per module (`fod` L1_0.1 s2, s3, s4; L2_0.15 s2, s3; 24 of them hidden after the weld on L1 s4).
  So a chip small enough to be "don't care" at pre-weld still costs welds.
- (`carrier_seating` L1_0.16, 48 bad seams on each of 5 seeds, is F1, already decided.)

**To close.** These are spec decisions, not fixes, like F1. For each, either tighten the in-spec limit
until its welds are good (terminal tilt), or make that size must-find at pre-weld (FOD), or accept
it and say so in the write-up's Limitations. Sourcing the real tolerances (D1) can move all three.
Numbers to re-check after F2's Fusion fix, which changes some of these modules.

### F14–F16 — What dataset v4 (V4G) showed (30 Dec 2026)

V4G: all 775 cases on `fixed` and `fixed+arm`, plus the s0 comparison, in
`data/dataset_v4g_52643340114/`. `plan_accept` accepted s1. The two setups scan separate placements
(each is its own pallet load), so a defect found by one and missed by the other is not evidence that
combining scans hurt. Every cell reading, and every pre-weld busbar reading, in `fixed+arm` came
from the fixed scan: no arm view of those stages is fine enough in X.

**F14 — X in 0.05 mm steps.** A pad's or busbar's edges are parallel to the laser line, so a whole edge
falls between the same two profiles, 0.1 mm apart. 99 % of fixed busbar X readings lay on the 0.1 mm
grid (σ of the error 0.042 mm against a 0.2 mm tolerance). Turning the module 1° in the scanner makes
each edge cross several profiles, so its outline is placed far inside the pitch (the slanted edge of
ISO 12233). `coverage.FIXED_YAW_DEG`. Measured on one shifted cell and one shifted busbar, 5
placements: worst X error 43 µm square on, under 1 µm turned. A 0.05 mm pitch gave 7 µm in the one
placement tried and doubles the scan. No extra scan time. Real parts will do less well: this is the
ideal sensor and perfectly straight edges (dataset 2). Task 1.5's and 2.9's coverage maps were
computed square on; the change to what the fixed line reaches has not been recomputed.

**F15 — the missing pad.** F10h's fix gave each *measured* cell an edge band (0.25 mm plus its motion)
in which residuals are put down to that motion. In `missing_pad` L0_1_s4 rounding (F14) made every cell
read 0.05 mm off, so the bands of the two cells beside the missing pad covered over half of the 1.5 mm
gap and the region was dropped. Now a region is judged against one cell's band at a time.

**F16 — the spinning side sweep.** Each capture takes Z, roll and pitch from ICP on the housing it sees.
A flat wall seen square-on looks the same turned about its own normal, so nothing holds that angle. It
usually stayed at zero, but 4 of 510 post-weld `sweep_side_y-1_200` captures turned by 1.1° to 9.3°
(and 2 pre-busbar `sweep_side_y+1_200` by 0.35°, with no alarm). The golden capture then missed the
plate's corners. `detect.observable` keeps only the motion the points can hold (`icp.min_observed`).
All 6 now stay at 0°.

Known cases: 9 added (F14–F16), and `known_cases/run.py` can run `fixed+arm`.

**Checked end to end (30 Dec):** 21 V4G cases rerun with the same seeds and placements. Three clean
modules (one per stage) stay clean. All 8 missed cell, yaw, busbar and pad cases are found, both
position false rejects pass, and both side-plate false alarms are gone. Of 6 weld and spatter cases, 3
false rejects pass, 2 misses become partial, and 1 is unchanged. These cases were picked because they
had failed, so the weld gains may be partly luck: V5G, on all 775, gives the rates. 200 tests pass.

### F17–F21 — What dataset V5G showed (30 Dec 2026)

V5G reran V4G's 775 cases on both setups with F14–F16 fixed (`data/dataset_v5g_52781261519/`). All 150
out-of-spec cell and busbar positions are found, and cell-position GRR went from 50.4 % and 39.2 % to
0.6 %. 69 of 1,550 results are still wrong, and most of them are welds. To find out whether the scan or the
detector was at fault, weld shapes were computed exactly, sampled with no noise and no camera, and put
through the detector's own weld code. The errors were still there, so they were ours. No step of the
validation had compared a weld reading with the true size: GRR covers busbar gap, cell position and
terminal height only.

**F17 — weld readings that were never calibrated.**

| Reading | What was wrong | Now |
|---|---|---|
| Height | The median over the whole arched bead reads 84 % of the peak, so every 0.11 mm change read about 0.095. | Height along the centreline, the middle 0.3 mm. |
| Length | Counted in 0.25 mm bins: 8.5 % or 10.6 % short, nothing between, against a 10 % limit. | Centreline height summed along the bead, over its crown: no steps. |
| Bow | Centre = median of the melted points, which moves in steps of the point spacing. The round ends pulled the fit 8 % short. | Centroid of the cross-section, read 0.75 mm in from each end. |
| Width | Distance between the outermost melted points: steps of one point, and 20 % too much change. | Cross-section over crown. Replaces F3's accepted limit. |
| Path drift | A straight-line fit took part of the wander with it. | RMS of what offset and bow leave, less the scanner noise seen from one bin to the next. |
| View | An arm end sweep runs its laser along the weld and samples across it every 0.1 mm (F14 again): a 0.11 mm bow read 0.034. | Of the views that see the whole stitch, the finest across it is used. |

F3 turned down an area-based width because it read good beads 3–5 % wide and a −0.1 mm crown as +7 % width.
Measured on the centreline crown it does neither: 0.3 % and 1 %.

**F18 — simulated welds that did not match their labels.**
- *Bead edges.* Beads were built from whole 0.05 mm grid cells, so each edge sat up to 0.05 mm inside the
  melt, by a different amount on each side. On a flawless scan a 0.11 mm bow read anywhere from 0.07 to 0.13. The outline now
  follows the exact edge of the melt; the centreline is within 0.0015 mm of the commanded path.
- *Buried drops.* Spatter was landed before the beads were laid, so a drop that fell on a bead sat inside
  it. Of the 16 V5G drops of 0.15–0.3 mm on or beside a bead, 8 stuck out by 0.013 mm or less and were
  labelled must-find. Drops now land on the bead.
- *Path drift's label.* The melt pool is wide against the wander and smooths it: a beam wandering 0.11 mm
  leaves a bead wandering 0.094. The label was the beam's, the tolerance is the bead's. The label is now
  how far the bead wanders.

**Consequence.** Every weld in the simulator changes shape slightly, so V5G's post-weld results can't be
compared case by case with later ones. Pre-busbar and pre-weld results are unaffected.

**F19 — side-plate dents held to the wrong scan's error.** A dent must stand out by more than the module
might still be out of place: half a sample of the scan that placed it. The code used the sample of the scan
being judged. The side sweeps are coarse (0.2 mm) but are placed by the fixed pass (0.1 mm), so they were
allowed 0.1 mm, exactly the depth of the dents they missed, with 0.001 mm of noise. They are now allowed
0.05. Over V5G's 9,805 captures the worst placement error was 0.037 mm. That covers the fixed
scanner and fixed + arm only; the arm alone broke this rule (F22).

**F20 — drops on and beside beads.** Whatever differs from the golden bead on a bead is put down to its
shape, because an in-spec bead may be 0.1 mm higher or 20 % wider (F6). Drops went with it, seen at their
full 0.3 mm. A bead's shape runs along it and a drop does not, so `bead_lumps` follows the bead's own
centreline and crown, takes the median cross-section over its length, and reports what stands above that in
one place. Not covered: the last 0.75 mm at each end, where the shape does change along the bead.

| Drop radius, on one weld through the sensor model | Fixed scanner | Arm |
|---|---|---|
| 0.15 mm | 2 of 60 (too few points: about 8 on the whole drop) | 60 of 60 |
| 0.2 mm | 45 of 60 (weakest on the bead's sloping sides) | 60 of 60 |
| 0.3 mm | 60 of 60 | 60 of 60 |

No false drops in 132 scans of 11 bead shapes: good, eight at about 90 % of a tolerance, and two far out of it.

**F21 — drops hanging over an edge.** Beyond a busbar's edge, a drop's points were compared with the surface
1.5 mm down. A 0.3 mm drop read 1.8 mm tall over 0.1 mm², and the rule that removes stray edge readings
(too deep for their size) removed it. An edge out of place, or a ray grazing one, puts a point on one face
or the other or between them, never above the higher one. So `stands_proud` compares each point with the
highest face near it, and a small, roughly round group at least 0.06 mm above that is a drop. "Near" is
0.25 mm, or a diagonal step between rays plus the placement error if that is more. The first form looked one
ray spacing out: in a close-up snapshot (0.29 mm) seven rays along a cap's edge missed the cap top beside
them and read as debris 6 mm tall. One arm case in eight showed it; the test is
`test_a_line_of_snapshot_rays_that_changed_face_is_not_a_drop`. A real scanner can throw spikes above an edge;
the ideal one here does not. Check this rule again when dataset 2 adds them.

**Checked on V5G's own cases, same seeds and placements.**

| | V5G | Now |
|---|---|---|
| Weld cases that read wrong (9 fixed, 4 fixed+arm) | 0 of 13 | 12 of 13; the last is the `missing_weld` name below |
| 0.1 mm side-plate dents, fixed+arm (3 cases) | 0 of 3 | 3 of 3 |
| 0.3 mm drops, fixed (5 cases) | 12 of 25 | 21 of 25; the other 4 are out of its sight |
| 0.15 and 0.3 mm drops, fixed+arm (3 cases) | 9 of 15 | 15 of 15 |

No false alarms on the final code, on clean modules, parts out of place within tolerance, dents and drops.
249 tests pass. These cases were picked because they had failed, and the same dataset was used to make the
fixes: V6G, on all 775, gives the rates, and the held-out set (1.13) is the real test.

**Still open from the same review.** Three 0.3 mm drops at the foot of a busbar's edge
(0–0.55 mm out, down on the terminal; L5_0.3_s3 and s4) are hidden from the fixed scanner: no points on the
drop at all. No rule can find them. The coverage map scores two of the three as looked at, so they count as
misses. One false alarm of 0.007 mm. A −0.3 mm crown leaves no bead and is called
`missing_weld`. The fixed scanner finds 3 of 19 drops of 0.15 mm on open surfaces; the arm finds 18.

### F22 — What V6G's smoke run showed: the arm alone (30 Dec 2026)

The smoke run failed 20 of 276 known cases: 18 for one cause, F19's new rule, all on the arm alone. V6G scans
with the fixed scanner and with fixed + arm, so none of these would have reached it, but the rule is shared.

**The cause.** F19 lets a module sit half a sample from where alignment put it: half a sample of the scan
that placed it. The fixed pass samples every 0.1 mm, so 0.05. The arm's own reference sweeps sample every
0.05, so 0.025. But a finer scan did not place the module better in proportion: the end plates of good
modules sat about 0.03 mm out and read as thousands of defects (2,655 on one clean module). F19 was checked on
the fixed scanner and fixed + arm only.

| Placement by | Worst error in X or Y | Allowed by F19 | Allowed now |
|---|---|---|---|
| Fixed scanner (V5G, 775 scans) | 0.034 mm | 0.05 | 0.05 |
| Fixed + arm (V5G, 9,030 captures) | 0.035 mm | 0.05 | 0.05 |
| Arm alone (smoke run, 1,238 captures) | 0.041 mm | 0.025 | 0.05 |

**The fix.** Never less than 0.05 (`residual.placed_tol`). Fixed and fixed + arm were allowed exactly that
already, so their results do not change.

Checked on six of the 18 cases, among them the worst (4,064 false alarms) and the clean module: 0 false alarms
in all six, and all four defects still found. 250 tests pass. The next smoke run covers the other 12.

**The two other failures** are one lifted busbar's welds, on two setups. Two of the undercuts they are scored
on are 0.0499 mm deep, inside the 0.05 limit. They used to read 0.062–0.076 and were reported, and that was the
accepted result. They now read inside the limit and are not. The accepted counts were wrong and are corrected.

13 cases came out better than accepted, 9 on the fixed scanner and 4 on the arm, after the 1° turn and
F17–F20. Their accepted values are raised so they can't slip back.

**Still open.** The arm alone places the module 0.012–0.016 mm too far toward −X on average, up to 0.036,
before the busbars and before welding; after welding, where it also sweeps along Y, it does not. The fixed
scanner had the same error (0.025 mm) until its 1° turn (F14). Its two reference sweeps run square to the
module, so the same turn should remove it. That is a view-plan change, for the Phase 3 lane.

### F23–F24 — What dataset V6G showed (31 Dec 2026)

V6G (775 cases, code of F17–F22) let no bad module through with fixed + arm: 0 of 485, against 15 in V5G. It
rejected 4 good modules of 290 and raised false alarms on 4 bad ones. Two causes explain 7 of those 8; the
eighth is the old 0.007 mm false drop.

**F23 — a tilted terminal taken for its cell moving.** A cell is placed from its two terminals' tops. A
terminal stands 6 mm tall, so tilted 0.93° its top sits 6 × sin 0.93° = 0.1 mm to one side of its foot. The
cell under it then read 0.05 mm off (the mean of the two terminals) without having moved. The module as
measured is rebuilt from such readings, and a cell moved toward a side plate pushes the plate out, so the
detector expected a 0.06 mm bulge that the scan did not show. That read as a 40 × 72 mm "missing region". It
was hidden until F19 lowered the side sweeps' allowance from 0.1 to 0.05 mm. Now each terminal's lean is taken
out before its cell is placed (`lean`), and the terminal in the rebuilt module tilts about its foot instead of
its top.

**F24 — a weld's allowed bow read as a drop.** Whatever differs from the golden bead on a bead the seam
measurement read is put down to its shape (F6). That was decided scan by scan. From 60° a busbar's top shows
as two strips of nearly equal size between the beads; the sweep takes one as the busbar and measures only the
weld on it. Which one it takes is close to a tie, and can change between two runs on the same scan. On the
other weld a 0.08 mm bow, inside the 0.10 limit, read as 0.067 mm of spatter: 3 of 5 such modules rejected.
F19 exposed this one too. It is the same bead in every scan, so once any scan has read its shape, that counts
in all of them. A bead no scan could read is still not excused.

V6G's scoring did not count F24's rejections as false alarms: the false drop sits on the labelled weld, so it
was "another finding there". The new known cases pin that count to 0 (`other: 0`).

**Checked on V6G's own cases, same seeds and placements.**

| Setup | Cases | V6G | Now |
|---|---|---|---|
| Fixed + arm, terminals tilted 0.93° | 5 | false alarms on 4 | on 0; the tilt still found in all 5 |
| Fixed + arm, welds bowed 0.08 mm (allowed) | 5 | 3 rejected | 0 rejected |
| Fixed + arm, drops of 0.15–0.3 mm | 15 | 67 of 75 drops found | the same 67 |
| Arm alone, 7 families and clean modules | 12 | (second smoke run) | same result in all 12 |
| Fixed scanner, 7 families, clean and gauge cases | 85 | | same result in all 85 |

Taking the lean out adds the noise of the tilt reading to a cell's position: 0.0005 mm (1 sigma), at most
0.0013 mm, over 14 cell-shift cases on the fixed scanner. The limit is 0.2 mm. 255 tests pass; the old detector
fails the three new ones that cover these faults. The drops in the table include two at a weld's edge that only
the 60° sweeps report, the ones F24 could have hidden. 7 known cases added (283 now).

~~**Still open.** The 0.007 mm false drop (short_weld L1_0.08_s4, fixed + arm) and one false 6-point lump on a
good weld (seam_deviation L0_0.125_s4, fixed scanner).~~ — **both gone in V7G, 1 Jan 2027** (F28, F31).


### F25–F28 — Readings near a limit: better edges, a margin, a second look (31 Dec 2026)

V6G let no bad module through, but some only just. Two copies of the same defect could read 6 % of the limit
apart, so a part barely past its limit could have passed. Three things were done about it: find out why
readings are off and fix that (F25–F27), reject slightly before each limit, by as much as a reading can still
be off (F28), and scan a weld again when its reading is that close (F28).

**F25 — edges read from one point.** A terminal or busbar was placed by the smallest rectangle around its
points. That rectangle rests on the outermost ones, so the noisiest single point decided where the edge was.
Now each side is the mean of the outermost points in 0.1 mm strips along it (`edge_rect`), hundreds of them on
a busbar, and its yaw comes from the same points. This only works across the laser line, where the noise is.
Along the travel, points sit on the 0.1 mm grid of profiles and averaging gains nothing, so there an edge
stays as it was (`on_grid`). The fixed scanner is turned 1° (F14) and gets the gain in both directions.

The same grid caused a rarer fault. A busbar is a whole number of profiles long, so in the arm's straight
passes both its ends can cross a grid line together, and it then reads 0.1 mm off, half its limit. That was
the case for 21 of 1,225 busbar readings in V6G, all after welding. A busbar is now placed from a scan whose
lines cross its ends at an angle (`Rect.fine`), as the turned fixed scanner's do, if there is one. (After welding
this did nothing until F31.)

**F26 — lining up on the side plates.** The scan is lined up on the housing's side plates first, from one
outermost point every 2 mm. Those are now medians over 0.1 mm slices, and the line through them starts from
the straightest half of the points, so a small bow in the sheet no longer pulls it. The worst line-up error on
10 modules went from 0.008 mm to 0.0005 mm.

**F27 — fitting a flat top.** Which points belong to a terminal's top was decided once, from a rough first
plane. If that plane was slightly tilted, one side lost points and the tilt read short: 0.475° for a true
0.496°. The points are now picked again from each new plane until nothing changes. How far from the plane a
point may lie comes from the scan's own height noise. The first version took it from the fit itself and
crept up the welds beside it; a test now covers that. From 60° a scan could also take a weld's top for the
busbar's. A top more than 0.05 mm off its design height is now refused.

**Reading errors, the same 10 cases per row at 0.8 and 1.1 × the limit, fixed + arm, % of the limit.**

| | V6G, typical (rms) | V6G, worst | Now, typical | Now, worst |
|---|---|---|---|---|
| Cell position | 4.6 | 9.8 | 0.3 | 0.7 |
| Terminal tilt | 2.8 | 5.9 | 0.6 | 1.3 |
| Terminal height | 0.6 | 1.0 | 0.1 | 0.3 |
| Busbar position | 1.0 | 2.1 | 0.3 | 0.6 |
| Weld length | 2.1 | 3.4 | 2.2 | 3.7 |
| Weld bow | 2.4 | 4.9 | 2.5 | 3.9 |
| Weld width | 2.7 | 5.8 | 2.8 | 5.9 |

Welds did not gain. Their errors are noise on a 1.25 mm wide bead, different in every scan. That is what the
margin and the second look are for.

**F28 — the margin.** The limits stay the drawing's. A reading rejects once it is closer to its limit than it
can be off by (`margin` in `detect.yaml`; ISO 14253-1 calls this a guard band). Each margin is how far under
the truth fixed + arm can read: mean error + 3 sigma. That is 1–3 % of the limit for parts, 8 % for a
busbar's yaw, and 2–10 % for welds. The limits in other tools (correction, dataset labels) do not move.

**F28 — the second look.** If the only thing between a module and a pass is a weld read within its margin of
the limit, on either side, the arm flies that pass twice more, a third of a profile over each time, and the
three readings are averaged. The mean is about √3 times steadier, so its margin is smaller. A module with any
other finding is rejected without the extra passes. The first result and the extra passes are kept in the
case's score (`second_look`).

**Two old false alarms.** A raised or sunken region under 0.02 mm is no longer reported: the 0.007 mm false
drop of short_weld L1_0.08_s4. The smallest real dent found in V6G read 0.059. The false 6-point lump on the
fixed scanner (seam_deviation L0_0.125_s4) stays. Trusting only the scan that samples a weld finest removed
it, but lost a real drop: the arm took a 0.3 mm drop on a weld's end for more weld, and only the fixed scanner
had it, also with 6 points (0.22 mm high, against 0.19 for the false one). Rejecting one good module in
several hundred is the better mistake.

### F29 — What the practice exam showed (31 Dec 2026)

The exam (`exam_cases`, 4,000 new modules, run once on a frozen detector) has something no dataset had: several
parts slightly off at once, inside their limits, on good modules too. A practice exam, drawn the same way from
other seeds, tries it out first. Its first 198 modules, fixed + arm:

| | Modules | Result |
|---|---|---|
| Bad | 106 | all rejected |
| Labelled bad, but not | 2 | passed, rightly |
| Good | 90 | 89 passed, 1 rejected |

**A small shift taken for dirt (detector).** A cell moved toward its side plate pushes the sheet out. The
detector builds that bulge into the module it expects, but only for a shift over half a sample, 0.05 mm,
because smaller ones used to be noise. A cell 0.043–0.050 mm off was read exactly and then ignored, and the
bulge showed up as up to 123 specks of dirt: on one good module and on three bad ones. Since F25 a shift reads
to 0.005 mm, so in a turned scan anything over 0.02 mm now counts (`edge_still`).

The first version of this and of the busbar rule in F25 did nothing. Both asked whether every edge had been
averaged, and in a real scan the ends never are. Their tests set that flag by hand. It now asks whether the
edge points are spread over the whole sampling step, and its test uses the points a scan really has.

**A label without its defect (generator).** Two modules were labelled with a terminal 0.22 and 0.26 mm too low
and read as perfect. They were: the same terminal had also been given a slight tilt, and a tilted terminal is
stood back on its cell, which undid the height. Such a draw is now refused, as is a defect on a cell or weld
that is missing. Every other deviation in the 198 modules was compared with its reading, and all are there.

**Numbering (scoring).** A missing weld is not in the labels, and every weld after it was looked up under the
wrong number. Verdicts were right, the readings kept for later analysis were not.

### F30 — Drops at a weld's ends (31 Dec 2026)

A module in the datasets has five drops, and any of them rejects it. Counted one by one, fixed + arm missed 14
of 110 (0.15–0.30 mm radius). So of modules with a single drop, about one in eight would have passed. Half of
the exam's weld-drop modules now have only one (`single`).

| Where the 14 were | Missed | Why |
|---|---|---|
| On or beside a weld, within 1 mm of its end | 8 of 8 there | the drop rule left the ends out: a weld's shape changes there |
| At a busbar's edge or foot | 6 | see below |

**The fix** (`end_lumps`). The perfect module's scan has the same weld ends. It is laid over the scan's,
carried by this weld's own path, width and height, and slid to where this weld really stops, since a weld may
end a millimetre early and be fine. Whatever stands 0.12 mm above it in one spot is a drop. How noisy the scan
is there is measured on the slopes of the same end: the fixed scanner is five times noisier in a weld's
crater than on the flat.

**The other six.** Not all had the same cause.

| Drop | Why it was missed | Done |
|---|---|---|
| 0.18 mm, 0.24 mm in from a busbar's edge | fell between two rules: too far in for the one that looks for drops on edges, near enough for the one that puts leftovers down to the edge | both now use the same 0.25 mm, measured in mm (`beside_edge`): the arm's points are 0.02 mm apart one way and 0.1 the other, so counting points did not measure it |
| 0.22 mm, 2.4 mm from a weld that was itself 0.53 mm out of place | put down to that weld's finding | left: this can only happen on a module that is already rejected |
| on a cell cap beside a terminal, or in the shadow of a busbar's end | no laser point reached it, in any scan | open, below |

### F31 — What the last check before V7G showed (31 Dec 2026)

All 289 known cases passed. Of 297 other modules, fixed + arm, one bad one went through and two good ones were
rejected, so V7G waited. Counting drops one by one (146, 7 missed) turned up a third fault.

**A drop at a busbar's foot.** The module's only defect was a 0.21 mm drop on a terminal, 0.12 mm from a busbar's
side. The arm saw it with 27 points, 0.20 mm high, and the detector put it down to the busbar's edge: anything
raised within 0.25 mm of an edge is, unless it stands above both faces (F21). A drop at the foot never can, as the
busbar's top is 1.5 mm up. But an edge is off by 0.05 mm and one sample at most, and the drop reached 0.33 mm out.
What lies beyond that reach, is compact, and stays below the upper face is now a drop (`foot_region`). In the
tests an edge moved by 0.03–0.2 mm gives none.

**Lumps that are noise.** Both good modules had 7–9 points of the fixed scanner's noise on a weld, 0.14 and
0.16 mm high. The arm had points four times closer together at the same places, on the bare weld. A lump is now
dropped if a finer scan has points beside at least 70 % of its own and they lie lower by more than half its height
(`_denied`). This is not the rule F28 took out, which believed the finer scan's *verdict*. A real drop's surface
is among both scans' points, so it stays.

**A busbar one profile off, again.** F25's rule asks which scans cross a busbar's ends at an angle. It looked at all
the edge points of an end, and the rounded corners, up to 0.5 mm back, hid the steps of the straight part. So
the answer was "none" for every busbar after welding: 0 of 980 readings came from the fixed scanner, and 11 were
0.1 mm off, half the limit. The detector built that shift into the module it expected, which hid a real 0.3 mm
drop beside the busbar. Only the straight part counts now. The old test used square corners; the new one runs
the real module's shape through the scanner model, and both fail on the old rule.

**An edge half on one line, half on the next.** The first version of that last fix stopped the detector with an
error on a good module. A camera snapshot's points are 0.28 mm apart, and one terminal's side lay on one line of
them for 37 strips and on the next for the other 37. The median of those is halfway, near neither, so no strip
counted as straight. Such an edge can't place a part, and now says so. In the module's 234 edges and another's
189, all others are at least 70 % straight.

**A green run with cases missing (check script).** The same error hit one known case, and its machine lost that one
and the 10 after it. GitHub still showed the machine green, because the script did not look at how the known cases ended.
It does now.

With both fixed, all 289 known cases and 331 tests pass. 199 modules (184 from the practice exam) were run again with
fixed + arm: every verdict is right, no false alarm, 141 of 146 drops found. Of the other five, four lie where the laser
hardly reaches or not at all, and one is beside a weld that was already rejected (F30).

**V7G, all 775 modules with the code of F23–F31.**

| | V6G, fixed + arm | V7G, fixed + arm | V7G, fixed scanner alone |
|---|---|---|---|
| Bad modules rejected | 485 of 485 | 485 of 485 | 476 of 485 |
| Good modules rejected | 4 of 245 | 0 of 245 | 1 of 245 |
| Modules with a false alarm | 5 | 0 | 0 |
| Drops found, 0.15–0.3 mm | 67 of 75 | 72 of 75 | |

Not counted as good: five modules with the carrier 0.16 mm proud. That is within its limit, but it lifts the busbars past
theirs, so they are rejected rightly (F1). Of the fixed scanner's nine, eight are dents on faces it can't see and one is a
0.15 mm drop. Its one good module has a weld bowed 0.08 mm, which it read as 0.101 with a limit of 0.10; the arm reads it
right. Four modules were given a second look.

**Still open: drops no scan reaches.** Beside each terminal the carrier leaves a slot about 1 mm wide and 7 mm deep, and a
busbar's end throws a 0.6 mm shadow. By the generator's spread of drops about the welds, 1.4 % land where fixed + arm
can't see them. F32 halves that.

### F32 — Seven passes from the other side (1 Jan 2027)

**What is hidden.** Every downward pass of the arm flew with the laser on the same side of the camera, so the slot beside
each terminal and the foot of each busbar's end stayed in shadow in all of them. More passes that look from the other side
were worked out with the coverage model. The arm's planner flew them from the current base position, moves between them included:

| Extra passes after welding | Hidden drops, coverage model | Arm time after welding |
|---|---|---|
| none | 1.42 % | 52 s |
| 2: along each terminal row, flown backwards | 0.98 % | 65 s |
| **7: those, and 5 across the rows, looking along the slots** | **0.47 %** | **79 s** |
| 12: those, and 5 more across | 0.30 % | 91 s |

Seven were added to `s1` (`inspection_plan.py both-sides`), 19 passes after welding in all. A second estimate, 40,000 drops
each tested ray by ray, gives 1.43 % before and 0.64 % after. The arm can't fly most passes across the rows (19 of 25 places)
with the camera on the one side, but can fly all of them with it on the other. No joint needs more than 46 % of its speed limit.

**What they changed.** The 255 post-weld modules of V7G were run again with the new plan: the same verdict on every one, no
false alarm, and the same 72 of 75 drops. Of the three still missed, one is hidden from the new passes too, and two are seen
but too small a patch for the detector's size rules. On a module with 90 drops, all in places the old passes could not see, the
old plan found none and the new one 21, of 40 that it sees clearly. So the passes bring the points, and the detector does not
yet use half of them.

**The welds read worse from them.** The detector reads each weld from the finest scan, and among equals from the one with
the most points on it. That became the two new row passes, for all 12,240 welds. From there a bead's width reads too
large: one of 0.16 mm, where 0.20 is the limit, read 0.1869 (V7G: 0.1640), and 0.1870 rejects. No verdict changed, but
4,000 new modules would have had good ones rejected.

**The fix.** The new passes only look (`"measures": false` in the plan, `looks_only` in the detector). They search for drops
and for anything left over, and neither place the module nor measure a part. On that module all 637 readings are
V7G's again, to 3e-8. In 163 post-weld modules on GitHub (run with the small-drop rule below as well) no weld reading
moved by more than 1 % of its limit. Two runs of the same code differ about as much: GitHub's machines have different processors.

**Memory.** With 20 scans the detector held 3 GB of aligned copies and went past 9 GB. A scan that is mapped from disk
now keeps its aligned copy there too: 7.0 GB at the peak, the same readings. GitHub's machines have 16 GB.

**Time.** A post-weld module takes 2.5 times as long to scan and judge in the simulation: 567 s against 223 s on GitHub.
The known cases are split over the machines anew for that.

**Drops that are seen and refused (`small_drop`).** Beside a wall only a drop's top comes back: its flanks are steep and shiny.
That patch, 0.05 x 0.15 mm in one case, was too small or too thin for the rules that keep grazed edges out. It now counts as a drop if
it is at most five times as long as it is wide (grazed edges: 40 and up), level, at least 0.10 mm and ten sigma up, and at a height that no design face near it has. That last point is what
tells it from an edge: a ray that crossed an edge reads the face on the other side, all along the edge.

It was tried first in a copy of the detector, on 163 post-weld modules and the 289 known cases. It finds both drops missed above (143 of 146
on those modules, before 141), with no false alarm on 121 good modules and no known case worse. On the module with 90 hidden drops it
finds 36 of the 40 in clear view. In 96 tests an edge moved, rounded or cut short gives none.

**All 775 modules again (1 Jan 2027, GitHub run 53169882173).** The seven passes and the small-drop rule together, against V7G:

| | V7G | Now |
|---|---|---|
| Bad modules rejected, fixed + arm | 485 of 485 | 485 of 485 |
| Good modules rejected, fixed + arm | 0 of 245 | 0 of 245 |
| False alarms, fixed + arm | 0 | 0 |
| Drops found, fixed + arm | 72 of 75 | 73 of 75 |
| Bad modules rejected, fixed scanner alone | 476 of 485 | 476 of 485 |

The five `carrier_seating` modules at 0.16 mm are rejected as in V7G, rightly: their busbars sit too high. The only new finding is the drop
in `spatter/L5_0.3_s4`. Of 73,356 weld readings 13 moved by more than 1 % of their limit, the most by 6.5 % (0.016 mm of offset). The six that
moved by more than 2 % are all on `weld_path_drift/L2_0.11_s1`, which reads one of two ways depending on the machine: a run from before V7G gave
exactly these values.

**Still open:** a real sensor can read heights in between at a step, which the simulated one never does, so this rule needs a check on
real scans. One of the 75 drops is hidden from all 19 passes.

**Long checks (check script).** GitHub stops a job after 5 hours, and 1,550 cases on 16 machines now come close. A long list is cut into more jobs
than there are machines: 32 of about 2 hours each, 16 at a time.
