# Visual models for the line (Phase 3, feature/phase_3)

Started 19 Dec 2026. Today every piece of line equipment is a box (module_spec.md §9). This list
swaps the boxes the viewer shows for real shapes. **Visual only:** collision stays the boxes, so
MoveIt planning, the layout checks and the cycle times do not change, and the GPU cost is
negligible after decimation (each part cut to a few thousand triangles, as tools/module_meshes.py
does for the module).

> **1 Jan 2027:** S1's cell ring, the whole of S1b (stack press, side-plate heads and channels, laser heads), the S4b
> press-down tool, the pallet pins and both GP4 grippers are done (`tools/line_cad.py`, STEP in `cad/line/`, see docs/error_budget.md). They are plain shapes that
> work. Replace any of them with a nicer Fusion model of the same size and origin. Their collision
> boxes were added with them, so the "visual only" rule below does not describe them.

## Where files go

| Source | Folder | Committed? |
|---|---|---|
| Your own Fusion models | `cad/line/<name>.step` (like `cad/inspector/inspector_flange.step`) | yes |
| Vendor downloads (Rexroth, SICK, ...) | `cad/vendor/<vendor>/<name>.step` | **no** (gitignored: no redistribution terms found; boxes stay as the fallback for anyone without them) |

STEP is fine in any unit (it carries its own). Leave out threads and internal detail.

## Rules for each model

1. **Stay inside the box.** A visual bigger than its collision box would show the robot clearing
   something it actually hits. If a real part needs more room, tell me: I grow the box and re-run
   the checks (layout_check, the station checks, executed_envelopes).
2. **Origin and axes as listed below.** If that is awkward in Fusion, use any origin and give me the
   offset; I place it.
3. Sizes below are the current boxes, in mm, x along the line (travel), y across, z up.

## The list, in order of impact per hour

### 1. Bosch Rexroth TS 2plus: conveyor, pallet, stopper (vendor, one session)
Free MTpro Online Designer (likely needs an account):
https://www.boschrexroth.com/en/de/c/planning-software-mtpro/ . Export STEP of:

| Part | Current box | Origin |
|---|---|---|
| Straight conveyor section, any length (1–2 m is fine; I repeat it along the line) | 281 wide, 100 deep, top at z 830; line is 13,139 long | belt top, centreline, at the section's start; +x = travel |
| Workpiece pallet closest to ours | 405 × 201 × 20 plate | top face centre (the module sits on it) |
| Stopper unit | none yet | belt top, centreline, under the stop point |
| Optional: lift/position unit at a stop | none yet | same as stopper |

If their pallet is not 405 × 201, send its size: the pallet size feeds the placement checks, so I
check before switching.

### 2. GP25 laser scanner head (your Fusion model)
No public CAD found for the head in Yaskawa's package (its manual calls it a "Small Galvano Scanner
Head"). Model a plausible remote-welding scanner head: body + exit window + fibre and air-knife stubs.
Real-world reference: SCANLAB intelliWELD II PR, 367 × 186.5 × 238 mm, 21–37 kg (brochure on
scanlab.de), heavier than our box allows, so keep it inside ours.

| Part | Current box | Origin |
|---|---|---|
| `s4b_scanner` | 200 (x) × 250 (y) × 250 (z) | robot flange face centre (= tool0), +z away from the robot |

Exit window centre at z = 250 (the box's far face); focus 329.5 below it (z = 579.5) is fixed.

### 3. Grippers (your Fusion models, or Schunk / Schmalz downloads)

| Part | Current box | Origin | TCP |
|---|---|---|---|
| GP7 cell gripper `s1_gripper`: two fingers clamping a cell's 26.5 × 91 mm ends from above | 24 (x) × 200 (y) × 150 (z) | flange face centre, +z out | z = 150 (finger tips); fingers open along y. Must stay 24 wide in x: it fits between neighbouring cells on a 28 mm pitch |
| ~~GP4 vacuum gripper `s4a_` / `s5_gripper`~~ **done 1 Jan**, now with a pin bar | 60 × 120 × 90 body, bar 414 long | flange face centre, +z out | cup faces at z = 100 (cups 10 proud of the body) |

### 4. Sensors (SICK downloads, check each product page's CAD section)

| Part | Count | Current box | Note |
|---|---|---|---|
| SICK Ranger3 + its laser, on each line-scan gate | 3 | 60 × 100 × 90 under the gate beam | place it as downloaded, I align it on the box |
| SICK midiCam2 5 MP + C-mount lens, S1 cameras | 2 | body 41 × 43 × 53, lens 30 × 30 × 35 | same |

(The HC10DT's Zivid and LJ-X are already in your inspector flange.)

### 5. Frames and stands (your Fusion models, aluminium profile; MTpro also has Rexroth profiles)

| Part | Count | Current box |
|---|---|---|
| Line-scan gate: 2 posts + beam | 3 | posts 60 × 60 × 1600, beam 60 × 660 × 60 |
| HC10DT portal frame: 2 posts, beam, drop column to the hung base | 3 | posts 100 × 100 × 2450, beam 100 × 3220 × 100, drop 200 × 200 × 450 |
| S1 camera stand: 4 posts, 2 beams | 1 | posts 40 × 40 × 1688, beams 40 × 1740 × 40 |
| Robot pedestals | S1 260 × 260 × 450; S4a, S5 220 × 220 × 675; S4b 500 × 500 × 200 | top face centre = robot base |

For these, one model per type is enough: send each at its box size and I instance it.

### 6. Magazines and the laser enclosure (your Fusion models)

| Part | Current box | Must keep |
|---|---|---|
| Cell magazine | 66 × 188 × 904 | the top height: it is the part's pick height |
| End-plate magazine | 50 × 188 × 904 | same |
| Carrier magazine (S4a) | 373 × 186 × 995 | same |
| CMC magazine (S5) | 290 × 90 × 998 | same |
| Cover magazine (S5) | 395 × 191 × 1005 | same |
| S4b enclosure: 2 end walls, 2 side walls, roof | walls 50 thick, 1900 high; side walls 792 long; roof 842 × 1420 × 50 | end walls' pallet opening (\|y\| ≤ 170, z 700–1100); an interlocked door on the −y side wall; panel framing makes it read as a real enclosure |

## What I do when files land

1. `tools/cad_to_mesh.py` (gmsh STEP → mesh, decimate, check the visual fits inside its box).
2. URDF visuals use the mesh when present, else the box; collision unchanged.
3. Screenshot every station, then you look in RViz (`python3 tools/station.py <station>`).

## Also on this branch (no models needed)

- Optional: S3 scan visual, a laser-line fan from the LJ-X during each sweep (like the S4b beam).
- A 2-minute screen recording of `station.py line --pallets 2` for the write-up and recruiters.
