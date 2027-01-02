# 3D models for the line (Phase 3, feature/phase_3)

Started 19 Dec 2026, rewritten 1 Jan 2027. What the line looks like in RViz, and which models are still missing.

**Still needed: six vendor parts.** Everything else is drawn by `tools/line_cad.py`. Until a vendor part is
there, a box of the right size stands in for it, and everything runs.

## The list

Put the files in `cad/vendor/<vendor>/`. That folder is not committed (we found no terms that allow passing the
files on), so anyone who clones the repo sees the boxes.

| # | Part | From | Save in | Stands in for |
|---|---|---|---|---|
| 1 | Bosch Rexroth TS 2plus, one straight conveyor section, 1–2 m | [MTpro](https://www.boschrexroth.com/en/de/c/planning-software-mtpro/) | `cad/vendor/rexroth/` | belt 281 wide, top at z 830 |
| 2 | TS 2plus workpiece pallet, the size nearest to 405 × 201 mm | MTpro | `cad/vendor/rexroth/` | plate 405 × 201 × 20 |
| 3 | TS 2plus stopper, and the PE 2 lift and position unit | MTpro | `cad/vendor/rexroth/` | nothing yet |
| 4 | SICK Ranger3, V3DR3-60NE31111 | [sick.com/1091560](https://www.sick.com/1091560) | `cad/vendor/sick/` | 60 × 100 × 90, under each gate |
| 5 | SICK midiCam2, I2D605M-2MCB71 | [sick.com/6071831](https://www.sick.com/6071831) | `cad/vendor/sick/` | 41 × 43 × 53 and its lens, S1 |
| 6 | SICK microScan3, MICS3-AAAZ40AZ1P01 | [sick.com/1075842](https://www.sick.com/1075842) | `cad/vendor/sick/` | nothing yet, at the inspection cells |

- STEP, as downloaded: any unit, any origin. I place it.
- **Write down the pallet's real size.** The placement checks use it, so I rerun them before switching.
- Not confirmed: whether MTpro's Online Designer needs an account, and which SICK pages offer a CAD file.

## Drawn by tools/line_cad.py

STEP in `cad/line/`, meshes in `src/motobat_description/meshes/line/`. Any of them can be replaced by a Fusion 360
model of the same size and origin (the script's header lists the origins).

| Station | Parts |
|---|---|
| S1 | cell buffer ring, GP7 cell gripper, pedestal, end-plate magazine, two camera frames |
| S1b | stack press, side-plate heads, laser heads, plate channels, enclosure frame with its doors |
| S2, and before S3b and S3c | line-scan gate |
| S3a, S3b, S3c | the frame the HC10DT hangs from |
| S4a, S5 | vacuum gripper with pin bar, pedestal, magazines |
| S4b | press-down tool, laser head, base plate, enclosure frame with its door |
| pallets | locating pins |

The laser head is Yaskawa's MOTOPAC-RL2D, shaped after the drawings in its manual (`analysis/scanner_head.py`,
±5 mm). Yaskawa publishes no CAD of it.

## Rules

1. **A shape stays inside its collision boxes.** Otherwise the picture shows a robot clearing something it would hit.
   `layout_check.py --verify` tests every shape that stands for a box. If a real part needs more room, the
   box grows first and the checks run again. Two things may stick out: suction cups, which press on the part, and the
   laser head's loose fibre.
2. The robots plan with the boxes, so a new shape changes neither paths nor cycle times.
3. Keep a part to a few thousand triangles.

## When a vendor file lands

1. STEP to mesh, cut down to a few thousand triangles, checked against its box.
2. The URDF uses the mesh if it is there, else the box.
3. A picture of each station, then you look in RViz: `python3 tools/station.py <station>`.

## Also open (no models needed)

- The three line-scan gates: show their laser line on a passing pallet, as the S3 arms do since 1 Jan 2027.
- A two-minute recording of `station.py line --pallets 2` for the write-up.
