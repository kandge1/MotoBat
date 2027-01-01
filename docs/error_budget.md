# Error budget for the assembly line

**One question this file answers: how far off can each part end up, why, and what brings it inside its limit?**

Started 1 Jan 2027 (Phase 3, task 2A: a line that makes few defects). The numbers come from
`analysis/error_budget.py`; run it to reproduce them. All values are in mm and degrees.

**The short version.** The robots are not what limits this line. The heights and thicknesses of the
cells as they arrive are, followed by fixed aiming errors at stations that have no camera.

| Tag | Meaning |
|---|---|
| **S** | Sourced (link at the end) |
| **D** | Derived: worked out from sourced numbers, or measured from the CAD |
| **A** | Assumed: nobody has given us this number |

## 1. How errors add up

Every placement error has two parts, like the error of an ADC:

- **Offset:** the same every time, for example a gripper mounted 0.15 mm off. Measure it once, subtract it.
- **Noise:** different every time, described by its standard deviation σ. It can't be subtracted, only
  made smaller where it starts.

Offsets add directly. Independent noises add as √(a² + b²), so the largest one dominates. The **total**
in this file is **offset + 3σ**, which about 99.7 % of parts stay inside. Carmakers usually ask for 4σ
between the average and the limit (Cpk 1.33).

An angle turns into a distance: 0.10° over a 166 mm half-length is 0.29 mm at the end of the part.

## 2. Before and after

"Before" is the line as it was simulated on 31 Dec 2026, with the gripper offset the S1 model assumes
(0.05 / 0.15 mm, 0.10°, A) applied at every station. "After" uses the fixes in section 4.

| What | Before | Fix | After | Limit | State of the fix |
|---|---|---|---|---|---|
| Cell rotation | 0.17° | squeezing the stack | < 0.001° | 0.10° (A) | in the simulation |
| Cell position along the line, squeezed | 0.81 | choose the order of the 12 cells | 0.18 | 0.20 (A) | in the simulation |
| **Terminal height: gap under a busbar** | **gap over 0.15 in 100 % of modules** | set cells from their terminal tops **and** press the busbars down | 0 of 4,000 modules | 0.15 (A) | press: CAD and line model. Setting from the top: **waits, see section 6** |
| Carrier, sideways | 0.62 | pins | 0.21 | 0.75 (D) | CAD and line model |
| Busbar in its carrier slot | up to 1.5 | clips in the carrier | to be set | 0.20 (A) | **waits, see section 6** |
| Weld aim | 0.60 | calibrate, and aim from S3b's measurement | 0.19 | 0.25 (A) | aiming is in the simulation; calibrating is assumed |
| CMC on the carrier's pegs | 0.50 | pins, and 6.6 mm holes | 0.14 | 0.30 (D), was 0 | CAD and line model |
| Cover, sideways | 0.64 | pins | 0.21 | none set | CAD and line model; needs a limit |

The "after" values for the carrier, weld, CMC and cover are sums on paper. The ROS simulation still places
those parts exactly, with no error.

## 3. Where each error comes from

### Cells, as the GP7 places them

| Source | Size | Tag |
|---|---|---|
| Gripper offset | 0.05 / 0.15 mm, 0.10° | A |
| Jaw noise, σ | 0.02 mm, 0.05° | A |
| GP7 repeatability | ±0.03 mm | S |
| Left after the camera loop, σ | 0.026 mm, 0.058° | D |

The loop removes the offset. It can't remove jaw noise, so 8 % of cells are turned too far.

### Cells, after the squeeze

The press pushes with about 3,000 N (S). Floor friction holds a cell with about 4 N (D), so the cells slide
until their faces meet. That takes out the rotation. It also erases the robot's position along the line:
each cell ends up wherever the thicknesses before it put it.

| Cell thickness, 3σ | Press stops at | Worst cell, 3σ | Modules with a cell past 0.20 |
|---|---|---|---|
| ±0.5 (S, a seller's listing; 3σ is A) | a force | 1.67 | 96 % |
| ±0.5 | a length | 0.81 | 87 % |
| ±0.5 | a length, cells in the best order (read by a gauge, σ 0.01, A) | **0.18** | **0.3 %** |
| ±0.1 | a length | 0.17 | 0.1 % |

**The squeeze needs the ordering.** In a full S1 run on 1 Jan 2027, with the cells stacked as they arrived,
1 cell was out of tolerance before the squeeze and 2 after it, up to 0.42 mm along the line. The squeeze
removes the rotation but makes the position worse, unless the cells go in by thickness. S1 now does that.

### Heights

Terminal top = cooling plate + cell height + terminal height. Each height is ±0.5 (S), which gives σ 0.24.
A busbar is stiff, so it rests on the tallest terminals and leaves gaps over the others.

| Cells set from | Busbar | Modules with a gap over 0.15 | over 0.30 (no fusion, A) |
|---|---|---|---|
| the cooling plate | loose | 100 % | 99.9 % |
| the cooling plate | pressed, 50 N a joint | 78 % | 45 % |
| what the simulation assumes today (A) | loose | 4 % | 0 % |
| their terminal tops (σ 0.022) | loose | 0.9 % | 0 % |
| their terminal tops | pressed, 50 N a joint | 0 % | 0 % |

**Pressing alone does not fix this.** It takes only about 16 N to close 0.15 mm, but the listed tolerances
give gaps near 0.8 mm, and bending copper that far between two terminals starts to bend it for good.

*Fixlist D1, the 0.1 mm limit between neighbouring terminals:* the paper does say that differences above
0.1 mm "may cause a flaw", but gives no source for the number. It adds that pressing the busbar down allows
more. It also gives a guideline of 5–10 % of the busbar's thickness for the gap: 0.075–0.15 for our 1.5 mm,
so our 0.15 is the loose end of it.

### Carrier, busbars, welds, CMC, cover

| Source | Size | Tag |
|---|---|---|
| Pallet position, σ | 0.03 mm, 0.01° | A (Rexroth's PE 2 lift unit is ±0.1 mm, S) |
| GP4, GP25, scanner repeatability | ±0.01, ±0.02, ±0.03 mm | S |
| Gripper offset | 0.05 / 0.15 mm, 0.10° | A, borrowed from S1 |
| S3b locating a busbar, σ | 0.002 mm along, 0.006 across, 0.013° | D (875 busbars of the V6G run) |
| Pin in its bush | 0.018 mm each way | D (12 mm H7/g6; the g6 half is from memory) |
| Part in its magazine nest | ±0.05 mm | A |
| Left after calibrating | 0.05 mm | A |

The offset is the largest entry, and it is the one that pins and calibration remove.

## 4. The fixes, and why each one works

1. **Squeeze to a length, not to a force (S1b).** With a hard stop at 355.0 mm, the 11 pads share the total
   thickness error. With a force stop, every error piles up at the far end.
2. **Choose the order of the cells.** Measure the thickness of the 12 cells waiting at the infeed, then
   place them so that thick and thin cancel as the stack grows. No cell is thrown away.
3. **Set each cell from its terminal tops.** The GP7's gripper gets a flat stop that touches the terminals,
   and the robot always stops at the same height. The soft gap filler under the cell takes up the
   difference. The height error is then the GP7's repeatability, not the cell's tolerance.
4. **Press the busbars down while welding (S4b).** One sprung sleeve round each of the 24 welds.
5. **Two pins on every pallet, and grippers that float.** The gripper's bushes drop over the pins and the
   floating mount lets it follow them. Robot and gripper offsets then no longer matter, as long as they are
   smaller than the pin's nose can catch.
6. **Aim the weld from S3b.** S3b already measures the busbars just before the weld. Send S4b what it saw.
7. **CMC holes of 6.6 mm** on 6.0 mm pegs.

**Ordering the cells (S1).** The twelve cells of a module wait in pockets on a turning ring. A gauge has read
each one's thickness on the way in, so the order is fixed before the first is picked. The ring turns the
wanted cell to the same pick point every time, so the robot's path does not change. While the robot is away
placing, the emptied pocket gets a cell for the next module (`cell_buffer.py`).

**Side plates while the press holds (S1b).** Once the press opens, something else has to carry the 3,000 N.
A new stop after S1 squeezes the stack, brings both side plates, welds them to the end plates at the four
corners, and only then opens. Each plate then pulls with 1,500 N. That is 9.9 N/mm², and it stretches the
plates, and so the stack, by 0.05 mm if they are aluminium and 0.02 mm if they are steel. That moves the
outer cells by 0.02 mm and changes nothing in section 2.

**Aiming the welds (S3b to S4b).** S3b's report says where every busbar is, and where the module sits on its
stop. S4b moves each of its 24 weld points onto the busbar's centreline, and along the line to the middle of
the stretch where busbar and terminal overlap. The scanner's mirrors do it, so the arm's path stays as taught.
Without a full report S4b does not weld (`weld_aim.py`).

Tested on the detector's real reports of 175 recorded modules (`analysis/weld_aim_check.py`). This counts the
detector's error only, not what S4b adds:

| Busbars | Worst weld off the centreline, taught points | Aimed from the report |
|---|---|---|
| up to 0.16 mm off (150 modules) | 0.211 mm | **0.033 mm** |
| up to 0.60 mm off (25 modules) | 0.631 mm | **0.036 mm** |

The busbar positions come from the line-scan gate just before S3b and took about 18 s to compute. The pallet
reaches S4b about 40 s after that scan, so the report can be there in time. In the ROS line S3b does not
scan: its report is drawn at random from the accuracy measured here.

## 5. What was built (1 Jan 2027)

`tools/line_cad.py` makes every shape. Each is a plain STEP solid that opens in Fusion, without a feature
history, and an STL for the simulation.

| Part | STEP | Notes |
|---|---|---|
| Cell ring, its stand, lane and gauge | `cad/line/cell_ring`, `cell_ring_base` | at S1, twelve pockets |
| Stack press, stand and arm | `cad/line/s1b_press_base`, `s1b_press_arm` | at S1b |
| Side-plate head, its stand | `cad/line/s1b_side_head`, `s1b_side_stand` | one of each per side |
| Side-plate channel, feeder belt | `cad/line/s1b_plate_channel_hi`, `_lo`, `s1b_plate_feeder` | through the cell's side wall, loaded from a shelf outside; 200 plates a side |
| Pair of fixed laser heads | `cad/line/s1b_weld_pair` | one per side, tilted 20° to pass the press arms |
| Pallet pin | `cad/line/pallet_pin` | 12 mm, two per pallet, both on the robots' side |
| Floating grippers | `cad/line/float_gripper_s4a`, `_s5` | 1.2 kg in aluminium; the GP4 carries 4 kg |
| Press-down plate and frame | `cad/line/s4b_press_plate`, `s4b_press_frame` | drawn as one solid: the springs are not modelled |
| CMC with 6.6 mm holes | `cad/module/cmc.step`, `module_assembled.step` | the 12 holes edited inside the files Fusion exported; nothing else in them changed. The Fusion design itself still has 6.0, so a new export would bring that back |

**Checked:**
- All seven robot stations run with the new equipment and the pins in their collision models. With a pin
  deliberately put 3 mm off, S4a refuses to place the carrier.
- New tooling against the module, in each working position: no overlap. The first gripper's cups hit the
  busbars by 0.5–1.3 mm; they were moved.
- Two modules through all eight stops in ROS: 16 of 16 jobs done. The cycle is unchanged at 57.3 s (conveyor at
  18 m/min) and 58.9 s (12 m/min), against a takt of 59 s. S3c is still the slowest at 53.7 s; S1 takes 50.1 s
  and S1b 4.5 s (A). The arms, swept through the motion they really made, keep their 0.10 m from each other.
- Cells in thickness order, three modules: worst cell 0.07, 0.08 and 0.06 mm off along the line, against 0.46,
  0.42 and 0.64 mm in arrival order.
- Aimed welds on the line, with S4b's own errors added: worst 0.11 and 0.10 mm off the busbar centreline,
  against 0.22 and 0.23 mm at the taught points. S4b refuses a module that S3b sent no report for.
- S1b's equipment against itself, the module, the pallet, its pins and the cell's walls, in 17 positions from a pallet
  passing to welding: no overlap, and nothing in the way of the four beams (`analysis/s1b_check.py`).
- Of the module's parts, only the CMC's mesh changed, and the inspection scans leave the CMC out.

**How the squeeze is simulated.** `stack_press.py` treats the stack as blocks with a spring (pad) between
each pair. `analysis/gazebo_squeeze.py` runs the same squeeze in Gazebo:

| Model in Gazebo | Engine | Error in the stack's length | Parts sink into each other by |
|---|---|---|---|
| rigid boxes, pushed with 3 kN | DART | 8.4 mm | 1.0 mm |
| rigid boxes, pushed with 3 kN | Bullet | 39 mm | 4.7 mm |
| rigid boxes, press told to reach a position | DART | 2.9 mm | 0.5 mm |
| rigid boxes, press told to reach a position | Bullet | 4.0 mm | 1.4 mm |
| **pads as springs** | DART | **0.0002 mm** | 0.001 mm |

## 6. Still open

1. **Setting cells from their tops raises every terminal by about 1 mm**, because the filler needs a
   nominal thickness to give and take. It fits under the cover. But it changes the module that the detector
   is being examined on, so it waits until V7GEXAM has run. The same goes for clips in the carrier.
2. **Welded side plates can't be undone.** They go on before the first inspection (S3a), as in
   `module_spec.md` §8. So when S3a says "swap this cell", the plates have to be cut off. Screws would allow it.
3. **The lift units.** The line model assumes 50 mm of lift at each stop. Rexroth's PE 2 lifts 2.5 mm and
   takes 300 N, pallet included. The S4b press needs about 1,200 N, so that stop needs the heavier PE 2/XH
   (60 kN, ±0.05 mm, 3 mm of lift).
4. **Clips in the carrier may not be needed.** An aimed weld stays on the copper with a busbar up to 0.96 mm
   off along the line; today's limit is 0.20 mm. A wider limit changes the detector, so it waits for V7GEXAM.
5. **The cover has no sideways limit.** It is exactly as wide as the module, so any error overhangs.
6. **The side-plate channels need a dark inside.** The plates are loaded from outside S1b's laser cell, through a
   channel in each side wall that is always open to the person loading (task 3.5b). Its shape keeps the light in, but
   only if its inside reflects less than 30 % at the laser's 1070 nm. Shiny steel that reflects 70 % like a mirror
   would let 8 to 12 times the eye limit out. So the lining has to be chosen, and measured at that wavelength.
   Not designed yet either: the follower that pushes the stack on, and a limit on the feeder belt's force, since a
   hand can reach it from the shelf. No pallet may queue in the doorway of either laser enclosure, or the shutter
   can't close: at S4b the old layout let one stop there, and that queue place is gone.
7. **Not budgeted:** calibrating the scanner (0.05 mm left over is assumed), laser focus height (the depth of
   focus is not recorded anywhere), heat growth, uneven pads, wedge-shaped cells, cell swelling, the end
   plates bending once only their edges are held.

**The numbers most worth finding:** a cell maker's datasheet with separate tolerances for thickness, can
height and terminal height. The two worst rows in section 2 rest on one seller's "±0.5 mm".

## Sources

- Terminal height and gap: [MDPI Batteries 6(3):47](https://www.mdpi.com/2313-0105/6/3/47)
- GP4: [Yaskawa flyer](https://yaskawa.co.il/wp-content/uploads/2020/08/Flyer_Robot_GP4_E_02.2021.pdf). GP7: Yaskawa DS-699-H. GP25: Yaskawa DS-873
- Lift units: Rexroth TS 2plus manual, [PE 2](https://www.manualslib.de/manual/726602/Bosch-Rexroth-Ts-2Plus.html?page=234) (for pallets up to 400 × 400 mm; ours is 405 long) and [PE 2/XH](https://www.manualslib.fr/manual/398331/Bosch-Rexroth-Ts-2Plus.html?page=242)
- Press force: [batterydesign.net](https://www.batterydesign.net/battery-cell/formats/prismatic-cells/)
- Cell size: [CATL 50 Ah listing](https://www.evlithium.com/nmc-battery/catl-50ah-nmc-battery-cell.html)
- 6.6 mm hole (the normal clearance hole for M6, ASME B18.2.8): [amesweb](https://amesweb.info/Screws/Metric-Clearance-Hole-Chart.aspx)
