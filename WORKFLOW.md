## Static defect generation and visualization on a battery in RVIZ ## 

# Terminal 1
cd ~/projects/MotoBat && source motobat_env.sh
rviz2 -d src/motobat_description/rviz/defects.rviz

with 

# Terminal 2 #all defect classes
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_defective

or

# Terminal 2 #only welding defects
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_welds --hide cover

or

# Terminal 2 #no defects, perfect welds 
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_clean --hide cover


## More things Terminal 2 can show ##

# Only one show_module.py at a time. Ctrl-C the one that is running, then
# start the next -- it wipes the old markers out of RViz by itself.
# Always /usr/bin/python3 here, never mb-venv: ROS's rclpy is built for
# Python 3.12 and the venv is 3.11, so it will not import inside the venv.

# the same defects at the size a real line makes them (tenths of a mm).
# Too small to see by eye -- read them off the boxes and labels instead.
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_realistic

# the module at an earlier step of the line. The default is post_weld.
#   pre_busbar = cells, terminals and housing only
#   pre_weld   = busbars placed, not welded yet
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_defective --stage pre_busbar
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_defective --stage pre_weld

# lay a see-through blue copy of the perfect module over the defective one,
# so anything that moved shows up as a step between the two
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_defective --ghost data/preview_clean

# leave parts out from the start (you can also untick them live in RViz)
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_defective --hide cover cmc carrier
#   parts you can hide: cooling_plate cells terminals_pos terminals_neg pads
#                       end_plates side_plates carrier busbars welds cmc cover fod

# make every part see-through (0 = invisible, 1 = solid)
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_defective --alpha 0.4

# placement check: one normal cell and one flipped cell with their terminals,
# overlaid on the cell_assembled from Fusion. If they don't line up, the
# generator is placing terminals wrong.
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/cell_check --stage pre_busbar --ghost data/cell_check/reference

# In RViz, under Defects -> Namespaces, every part (part/...), every defect
# type (defect/...) and every weld result (consequence/...) has its own tick
# box. Untick consequence/labels to see the welds without the text.


## Preliminary sensor scans (task 1.3) ##
# Simulated sensor point clouds of a generated module, shown on top of it.
# Post-weld scans leave the CMC and cover off: inspection happens before
# they go on.
#
# Four terminals. Terminals 1 and 2 are exactly the ones from the top of
# this file -- RViz, and the module you want to scan. Terminal 3 runs the
# scan, which is a one-off: it writes a file and finishes. Terminal 4 puts
# that file into RViz on top of the module.
#
# Scan the same module Terminal 2 is showing (data/preview_welds below),
# otherwise the cloud won't line up with the parts.

# Terminal 1 #start rviz
cd ~/projects/MotoBat && source motobat_env.sh
rviz2 -d src/motobat_description/rviz/defects.rviz

# Terminal 2 #the module to scan, here the welding defects
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_welds --hide cover cmc

# Terminal 3 #run the scans
# This one DOES use the venv (mb-venv): the scanner needs Open3D, which only
# lives in the venv. Pick whichever sensors you want. Each one prints what it
# is doing as it goes: the sensor settings, the scan plan, a progress line per
# batch (how many rays, how many points kept, what the rest were lost to),
# then a table by surface material: points kept, noise, how much light came
# back, and why points were lost (miss, range, grazing, shadow, dark, glare).
cd ~/projects/MotoBat && source motobat_env.sh
mb-venv                                  # alias from motobat_env.sh
# or, if motobat_env.sh isn't sourced in this terminal:
source ~/motobat/venv/bin/activate
# prompt should now start with (venv). "Command 'python' not found" means you
# skipped this: Ubuntu has no system `python`, only the venv provides it.
python -m defectgen.scan data/preview_welds --sensor line_scan      # the fixed Ranger3 station: the whole module passes under it
python -m defectgen.scan data/preview_welds --sensor profilometer   # the Keyence on the robot wrist: one sweep along the +Y busbar row
python -m defectgen.scan data/preview_welds --sensor snapshot       # the Zivid on the robot wrist: one 3D picture from above
python -m defectgen.scan data/preview_welds --sensor photos         # the Zivid's 2D camera: four close-up photos (see below)
# the three 3D sensors each write data/preview_welds/scans/post_weld_<sensor>.npz
# (and a .ply you can open in MeshLab; the snapshot also writes
# post_weld_snapshot_2d.png, its one wide 2D picture).

# --sensor photos: one 2D photo per quadrant -- half the module's length on
# one terminal row, 6 terminals each. Terminals are numbered like a 24-pin
# chip: looking down with the cell-0 end at the top, T1 is top-left, T1-T12
# run down the left row and T13-T24 back up the right. The camera is centred
# between T3/T4, T9/T10, T15/T16 and T21/T22, from as close as the Zivid can
# work (300 mm), at its full 2448 x 2048 resolution. Each photo is cropped
# to its quadrant, defects are boxed, every terminal is labelled T1..T24, and
# the four are stitched into one picture of the whole module. About 25 s.
#   --no-stitch           skip the stitched picture
#   --include cmc cover   put the CMC and cover back in (post-weld inspection
#                         happens before they go on, so they are left off)
# Everything lands in one new folder,
# data/scan_logs/<date>_<time>_preview_welds_post_weld_photos/
#   photos/q1_pins_1-6.png ... q4_pins_19-24.png    the four quadrant photos
#   photos/stitched.png                             the whole module, stitched
#   annotated/                                      all five, defects boxed, terminals labelled
#   defects/NN_<defect>.png                         one zoomed close-up per defect
# Open the latest set in an image viewer to zoom in:
xdg-open "$(ls -d data/scan_logs/*_photos | tail -1)/annotated/"
# Resolution is the real camera's: 0.12 mm per pixel at 300 mm, so a quadrant
# photo is about 720 x 1480 pixels. The pictures are a display render, not a
# frozen sensor model -- good for looking, not for measuring.

# speed knob for the two line sensors: how fast the robot sweeps (or the
# conveyor moves, for line_scan) in mm/s, and how many profiles the sensor
# fires per second. Points along the sweep land speed/rate mm apart, so
# slower = denser, and the log prints how long the real scan would take.
python -m defectgen.scan data/preview_welds --sensor profilometer --speed 50  --rate 1000   # 0.05 mm apart (the default spacing)
python -m defectgen.scan data/preview_welds --sensor profilometer --speed 200 --rate 1000   # 4x faster, 4x sparser
python -m defectgen.scan data/preview_welds --sensor line_scan    --speed 100 --rate 1000   # conveyor at 100 mm/s
# Without --speed/--rate, the spacing comes from the frozen sensor config.
# Faster isn't free: firing more profiles per second means each one is
# exposed for less time, so less light comes back -- watch "dark" and the
# noise column climb on copper and welds. The log prints the exposure. Each
# sensor has a maximum rate (Keyence 16000/s, Ranger3 7000/s) and refuses
# more. The motion itself is perfect for now -- no robot vibration yet.

# height knob for the two line sensors: how far above the terminal tops the
# sensor sits, in mm (default: its reference distance -- 245 for the Keyence,
# 500 for the Ranger3 station). Farther = wider line but coarser points and
# more noise (noise grows with distance squared). The Keyence only measures
# within 245 +/- 34 mm; outside that, the log warns and points drop as "range".
python -m defectgen.scan data/preview_welds --sensor profilometer --distance 215   # close: fine and quiet
python -m defectgen.scan data/preview_welds --sensor profilometer --distance 275   # far: wider, noisier

# other options: --stage pre_busbar|pre_weld, --seed N for different noise,
# --out somewhere/else.npz, --quiet for just the last line

# Every run also gets its own folder in data/scan_logs/, kept as a history:
#   data/scan_logs/<date>_<time>_<run>_<stage>_<sensor>/
#     scan.log       everything it printed
#     summary.json   the numbers: settings, sensor params hash, points kept
#                    and lost per reason and per material
# (the point clouds themselves stay in data/<run>/scans/, they are big)

# Terminal 4 #show the scans in rviz, on top of the module
# Back to system python (no mb-venv) -- same reason as Terminal 2.
# Each sensor shows up as its own display in RViz's left panel:
# "Line scan (Ranger3)", "Profilometer (LJ-X8200)", "Snapshot (Zivid)", plus
# "Zivid 2D", the Zivid's one wide picture, and "Zivid photos (stitched)",
# the four quadrant photos stitched -- shown automatically when
# --sensor photos has been run. Tick and untick them to compare.
# (Restart RViz from Terminal 1 once after updating, to pick these up.)
cd ~/projects/MotoBat && source motobat_env.sh

# one sensor
/usr/bin/python3 src/motobat_description/scripts/show_scan.py data/preview_welds/scans/post_weld_profilometer.npz

# all three at once, on top of the module (toggle them in RViz)
/usr/bin/python3 src/motobat_description/scripts/show_scan.py data/preview_welds/scans/post_weld_*.npz

# all three next to each other instead of stacked: line scan on one side,
# profilometer in the middle (on the module), snapshot on the other side
/usr/bin/python3 src/motobat_description/scripts/show_scan.py data/preview_welds/scans/post_weld_*.npz --side-by-side

# To change what is shown, Ctrl-C and run it again.
#   --colour height     (default) rainbow by height -- these colours are NOT the
#                       parts, every dot is a measured point coloured by how high it is
#   --colour material   one colour per surface it landed on: copper, aluminium, plastic, ...
#   --colour signal     how much laser light came back to the camera:
#                       blue = barely enough (nearly dropped), red = nearly glare
#   --max 2000000       show at most this many points per sensor (RViz slows above ~2 M)
#
# What you are looking at: each dot is one simulated measurement. The grain is
# sensor noise. The dark outline around terminals and busbars is triangulation
# shadow -- spots the laser lit but the camera could not see, so the sensor
# returns nothing there. Untick "Defects" to see the clouds on their own.
#
# The Zivid 2D picture is also saved as a file you can open directly:
#   data/preview_welds/scans/post_weld_snapshot_2d.png
# The washed-out white on the metal under the camera is glare -- the same
# glare that drops 3D points there.


## Detection (task 1.4) ##
# Point clouds in, a list of defects out, scored against the labels the
# generator wrote. Detection itself needs only the venv; RViz is for looking
# at the result. Same four terminals as the scans above:
#   Terminal 1  RViz, as always
#   Terminal 2  the module, at the stage being inspected
#   Terminal 3  scan, then detect (venv)
#   Terminal 4  what detection found, boxed on the module (NEW: show_detections.py)
#
# Use the matching --stage everywhere: pre_busbar finds cell, terminal,
# polarity, pad and FOD defects; pre_weld busbar pose, busbar gap and carrier
# seating; post_weld the welds and spatter.

# Terminal 1 #start rviz (restart it once after updating, to get the new "Detections" display)
cd ~/projects/MotoBat && source motobat_env.sh
rviz2 -d src/motobat_description/rviz/defects.rviz

# Terminal 2 #the module being inspected, here the weld demo
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_welds --hide cover cmc
# for the clean check instead:
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_clean --stage pre_busbar

# Terminal 3 #scan, then detect
cd ~/projects/MotoBat && source motobat_env.sh && mb-venv
python -m defectgen.scan data/preview_clean --stage pre_busbar --sensor line_scan
python -m defectgen.detect data/preview_clean --stage pre_busbar     # a clean module: expect no findings
python -m defectgen.scan data/preview_welds --stage post_weld --sensor line_scan
python -m defectgen.detect data/preview_welds --stage post_weld      # the weld demo, scored

# Terminal 4 #what detection found, on top of the module
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_detections.py data/preview_welds --stage post_weld
# One box per finding (findings on the same part share one), with a tag:
#   green   found        right class, right place
#   red     false alarm  nothing there
#   amber   knock-on     a finding on a defect of another class (see "other" below)
#   magenta MISSED       the truth box of a defect it did not find; the tag says
#                        what, if anything, was found there instead
#   cyan    unscored     the run has no labels
# Untick "Defects" (Terminal 2's truth boxes) to see only what detection said.
# Under Detections -> Namespaces, each colour toggles on its own.
# show_scan.py still works exactly as before (Terminal 4 of the scan section),
# in another terminal at the same time if you want the cloud too:
/usr/bin/python3 src/motobat_description/scripts/show_scan.py data/preview_welds/scans/post_weld_line_scan.npz

# Which scans it uses: every data/<run>/scans/<stage>_*.npz that is a scan of
# the module as it is now. A scan is skipped, with a line saying why and the
# command that rescans it, when it was saved before 6 Nov 2026 (no ray index),
# is of another stage, or is of the module before it was last regenerated.
# Scans also record --include, so detection compares against the same parts.
# Scan with more than one sensor and each feature is measured by whichever
# capture saw it best. Or name them (then a stale one is an error, not a skip):
python -m defectgen.detect data/preview_welds --stage post_weld \
    --scans data/preview_welds/scans/post_weld_profilometer.npz

# What it prints:
#   the alignment per capture (what it registered to: the housing),
#   one line per finding: class, size (mm or deg), which feature, where, which capture,
#   anything no capture saw ("not seen by any capture") -- not passed, just not looked at,
#   and, if <stage>.labels.json is there, a table per class:
#     TP     found, right class, right place
#     FN     a defect it should have found and did not ("missed as" says what it
#            found there instead, if anything)
#     FP     a finding with no defect under it
#     other  a finding on a defect of another class -- usually a real knock-on
#            effect, e.g. busbars riding high on a carrier a reversed cell lifted
# The full report goes to data/<run>/detections/<stage>.report.json: every
# measurement (each terminal's height, each cell's dx/dy/yaw, each gap, each
# seam's offset/bow/width), not just the findings. The scoring, finding by
# finding and label by label, goes next to it as <stage>.evaluation.json --
# that is what Terminal 4 draws.
#
# The demo modules stack many defects on purpose; the realistic one has a
# reversed cell that lifts the carrier ~3 mm and spoils every weld after it.
# One defect per module is what a detector is judged on (task 1.7 builds that
# dataset); the demos are for looking at.
# Thresholds: defectgen/src/defectgen/configs/detect.yaml (tagged S/D/A).


## Coverage and view selection (task 1.5) ##
# Which required surfaces each approach can measure, in one capture: the fixed
# Ranger3 line-scan (one pass) and the arm's wrist sensors (Zivid snapshots,
# Keyence sweeps) picked by greedy set cover. Computed on the clean module, so
# no generated run is needed. Uses the venv; heavy-ish (all three stages, a few
# minutes; candidate views are cached under data/coverage/cache/, so reruns
# take seconds). Check the other lane is not running Gazebo first.

# Terminal 3 #compute
cd ~/projects/MotoBat && source motobat_env.sh && mb-venv
python -m defectgen.coverage                       # all three stages
python -m defectgen.coverage --stage post_weld     # one stage
# Follow it live from another terminal: tail -f data/coverage/run.log
#   (only if you redirect: python -m defectgen.coverage > data/coverage/run.log 2>&1)
#
# What it prints per stage: what each class needs (smallest defect size D ->
# sample spacing D/2), then a table:
#   fixed    % of the class's surfaces the line-scan measures
#   arm      % the arm's chosen view plan measures
#   ceiling  % any of the candidate arm views could measure
#   both     fixed + arm plan together
# then the arm plan in order: each view, its time, what it added.
# Files in data/coverage/:
#   <stage>.json          every number above, plus each candidate view alone
#   <stage>.plan.json     the arm's views (sensor poses in the module frame, mm):
#                         what task 2.5 turns into robot motion
#   <stage>.patches.npz   per-surface-patch results, for the viewer below

# Terminal 2 #the module at that stage, to see the coverage on top of
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_module.py data/preview_clean --stage post_weld --hide cover cmc

# Terminal 4 #coverage and the view plan in RViz (restart RViz once to get the displays)
cd ~/projects/MotoBat && source motobat_env.sh
/usr/bin/python3 src/motobat_description/scripts/show_coverage.py --stage post_weld
/usr/bin/python3 src/motobat_description/scripts/show_coverage.py --stage pre_busbar --class handling_damage
# "Coverage": one dot per required ~1.5 mm patch
#   green both see it / blue only the arm (what the arm adds) / orange only the
#   fixed scan / red neither
# "View plan": yellow arrows = Zivid snapshots, purple lines = Keyence sweeps
#   (arrow = line of sight), numbered in the order flown.
# --class picks one class (names as in the table); default is all classes, where
# a patch counts as seen only if it is seen for every class that needs it.


## Labelled dataset (task 1.7) ##
# Modules with one injected defect each, swept over size around each class's
# tolerance, several seeds per size, scanned by the fixed line-scan and by the
# arm's 1.5 view plan (needs data/coverage/<stage>.plan.json: run the coverage
# section first), detected and scored. Heavy: check the other lane is quiet.
# Stop it any time (Ctrl-C); rerunning skips finished cases.
# Run from the repo root: outputs go to data/dataset relative to where you start it.

cd ~/projects/MotoBat && source motobat_env.sh && mb-venv
python -m defectgen.dataset --tier pod --pilot      # one case per family (its largest size): a smoke test
python -m defectgen.dataset --tier pod --list       # what the full tier contains, without running it
python -m defectgen.dataset --tier pod              # P/R, POD, fixed vs arm
python -m defectgen.dataset --tier clean            # clean modules: false alarms per module
python -m defectgen.dataset --tier grr              # %GRR: 10 parts x 3 pallet loads x 2 trials
python -m defectgen.dataset --tier pod --family spatter fod --setups fixed   # a slice
python -m defectgen.dataset --tier pod --summary    # what the tier holds so far: outcomes per family x size
python -m defectgen.dataset --tier pod --rescore    # after a scoring-rule change: re-score stored reports, no
                                                    # detection (light; not while that tier is running)
# The two setups can run separately: --setups arm after --setups fixed adds the arm
# column to the same cases (a case's index line keeps both). Cap the memory, so a long
# run that overruns kills itself instead of freezing the desktop:
systemd-run --user --scope -p MemoryMax=7G -p MemorySwapMax=0 python -m defectgen.dataset --tier pod --setups fixed
systemd-run --user --scope -p MemoryMax=7G -p MemorySwapMax=0 python -m defectgen.dataset --tier pod --setups arm
# Each finished case prints one line:
#   [12/565  2%] terminal_height  L2_0.11_s3  must_find  fixed: hit  meas 0.1101 fa 0 (44 s)  arm: ...
#   truth:   must_find (out of spec) | in_spec (must NOT be flagged) | dont_care (below a
#            presence threshold; kept for the POD curve only)
#   outcome: hit / miss / partial (must_find), or not_covered: missed where this setup
#            does not look by design (1.5's coverage map); pass / false_reject (in_spec);
#            found / not_found (dont_care); clean_ok / false_reject (clean modules)
#   meas:    what detection measured for the injected feature (POD a-hat, GRR reading)
#   fa:      false alarms elsewhere on the module
# Files, under data/dataset/<tier>/: index.jsonl (one line per case) and per case
# <family>/<case>/{case.json, labels.json, fixed|arm.report.json, fixed|arm.score.json}.
# No point clouds are kept: every case regenerates bit for bit from its seed.
# Sizes, seeds, fixture error: defectgen/src/defectgen/configs/dataset.yaml (tagged S/D/A).

# The numbers from the stored dataset (light: reads JSON, safe beside a running tier):
python -m defectgen.validate pr                     # 1.8: recall, false rejects, precision, false
                                                    # alarms, Wilson 95 %, per class and family
python -m defectgen.validate grr                    # 1.9: %GRR, AIAG ANOVA (appraiser = pallet load)
python -m defectgen.validate pr --setup arm         # the same for the arm column
# Tables print as markdown; the full numbers go to data/dataset/validation/<what>.<setup>.json.


## Regenerate the preview data ##
# Everything under data/ is generated, not in git. Run these after a fresh
# clone, or after any change to defectgen, or the viewers show old modules.
# Uses the venv.

cd ~/projects/MotoBat && source motobat_env.sh && mb-venv
python -m defectgen --out data/preview_clean                                # no defects
python -m defectgen --out data/preview_defective --demo-defects             # every defect class, exaggerated
python -m defectgen --out data/preview_realistic --demo-defects realistic   # every class, real-line sizes
python -m defectgen --out data/preview_welds --demo-defects welds           # weld defects only
python -m defectgen --out data/cell_check --cells 0 3                       # the placement check

# same defects, different random scatter (only the spatter moves)
python -m defectgen --out data/preview_defective --demo-defects --seed 7


## Tests ##
# Run these after changing anything in defectgen. Uses the venv.

cd ~/projects/MotoBat/defectgen && mb-venv
pytest -p no:launch_testing -p no:launch_ros            # everything, a few minutes
pytest -p no:launch_testing -p no:launch_ros -k weld    # only the weld tests
pytest -p no:launch_testing -p no:launch_ros -k scan    # only the sensor tests
pytest -p no:launch_testing -p no:launch_ros tests/test_detect.py   # only detection
pytest -p no:launch_testing -p no:launch_ros tests/test_coverage.py # only coverage
pytest -p no:launch_testing -p no:launch_ros tests/test_dataset.py  # only the dataset logic

# After ANY change to detection: the detection regression (heavy; each group runs
# whole modules through scan + detect). From ~/projects/MotoBat, in the venv:
python -m defectgen.regress single --sensors line_scan      # one defect per module, every class
python -m defectgen.regress single --sensors prof+ prof-    # same, two Keyence sweeps
python -m defectgen.regress fixture                          # with a fixture error
python -m defectgen.regress seeds                            # clean modules, 3 noise seeds: 0 findings
python -m defectgen.regress subtol                           # under tolerance: 0 findings
python -m defectgen.regress arm                              # clean modules through the arm's 1.5 view
                                                             # plan, placed and with a fixture error: 0 findings
# Each line: TP / FN / FP / other per module, then every finding. FP must stay 0.
# If an arm case raises findings, see why (registration error per capture, the
# housing strips each view saw whole or cut, what the residual pass assumed):
python -m defectgen.probe_arm --stage post_weld --fixture
# Heavy jobs: cap them so an overrun kills the job, not the desktop:
#   systemd-run --user --scope -p MemoryMax=7G -p MemorySwapMax=0 python -m defectgen.regress single
# The -p no:... flags matter: with ROS sourced, pytest picks up ROS's own
# test plugins and dies before running anything.


## Arm view plan in RViz (task 2.5) ##
# The HC10DT flying one stage's inspection views (the 1.5 view plan) from a
# chosen base, in RViz. Everything you see was checked by MoveIt: each view's
# pose, each sweep's straight line, and every move between views (planned by
# OMPL). None of it may enter the red keep-out box (module + 5 cm), the pallet,
# the support under it, the floor or the robot's own mount.
# Runs from the MotoBat-arm folder (the arm lane), not ~/projects/MotoBat.
# One terminal does it all. Ctrl-C closes RViz, the module and the arm together.
# About 4 GB in all with --scans (RViz alone up to 2.5 GB); no Gazebo.

# Terminal 1
cd ~/projects/MotoBat-arm && source motobat_env.sh
ros2 run motobat_hc10dt_moveit_config view_plan.py --base A --scan weld

# --base    a named robot placement, from
#           src/motobat_hc10dt_moveit_config/config/view_bases.yaml
#             A  hung from an overhead frame above the conveyor (no turntable)
#             B  on a floor pedestal beside the conveyor (no turntable)
#           Add your own there: a name, mount (floor | ceiling), bx (along the
#           module), d (out from its centreline), bz (above the pallet top; below
#           is negative), pad (keep-out, m). The first run of a new or changed base
#           computes its plan (about a minute) into data/reach/base_<name>/.
# --scan    which inspection station to fly
#             busbar  = pre_busbar   cells, terminals, pads, before the busbars
#             preweld = pre_weld     busbars placed, not welded
#             weld    = post_weld    the welds (default)
#             all     = the three in turn, the module changing with each
# --view    only one view: its number on screen (e.g. --view 3) or its name
# --sensor  only the Zivid snapshots (snapshot) or only the Keyence sweeps (profilometer)
#           With --view or --sensor the arm goes home between views.
# --rate    playback speed: 0.3 = a third of real speed (default 1 = real time)
# --step    stop at every view until you press Enter in this terminal
# --once    fly once, then leave RViz open until Ctrl-C
# --no-rviz RViz is already open from an earlier run (reuse it)
# --recompute  recompute the base's plan (after changing the plan or the scene)

# what each base reaches and how long each station takes, without RViz:
ros2 run motobat_hc10dt_moveit_config view_plan.py --list

# Examples:
ros2 run motobat_hc10dt_moveit_config view_plan.py --base A --scan all --rate 0.5
ros2 run motobat_hc10dt_moveit_config view_plan.py --base B --scan busbar --step
ros2 run motobat_hc10dt_moveit_config view_plan.py --base A --scan weld --view 4 --rate 0.3
ros2 run motobat_hc10dt_moveit_config view_plan.py --base A --scan preweld --sensor snapshot

# What you are looking at:
#   top left   station | view number of how many | view name
#              what the sensor does (snapshot, or sweep length and speed)
#              what the arm is doing now, and t = robot seconds into the station's cycle
#   numbers    every view of the station, where it looks (white); the current one is
#              big and yellow; red "Nx" = this base cannot reach that view
#   green      the Zivid's field of view, bright while it captures
#   purple     the Keyence laser fan and its measuring band, bright while it sweeps;
#              the yellow line is the strip being measured
#   red box    the keep-out volume, module + 10 cm
#   green      the placeholder conveyor (base A): the pallet is lifted 50 mm off its belt
#              at the station, so the sensor head clears the belt past the module ends
# Times are real robot time at full joint speed (accelerations assumed): the
# snapshot is 0.1 s but held on screen longer so you can see it.
# Tick "Collision Enabled" under HC10DT in RViz's left panel to see the shapes
# MoveIt checked instead of the robot's skin.
# The camera centres on the module; drag to orbit, scroll to zoom.

# Find better bases (heavy-ish, minutes; writes data/reach/<out>/reach.json and
# prints the best placements; put the one you like in view_bases.yaml):
/usr/bin/python3 src/motobat_hc10dt_moveit_config/scripts/view_reach.py --mount ceiling \
    --out data/reach/my_search --bx 0 0.1 --d 0.2 0.3 --bz 1.0 1.2


## Simulated scans along the flight (what each view actually measures) ##
# Two different commands, in two different terminals:
#   WATCH (Terminal 1, system python, NO venv): RViz, the arm flying, each view's
#         points appearing as it is captured, and the detection boxes.
#   MAKE  (Terminal 2, venv): computes those scans. No RViz. Only needed for a new
#         module or after changing the plan; the weld_walls scans already exist
#         (all three stations, bases A and B, 18 Nov), so skip straight to WATCH.

# Terminal 1 #WATCH -- this is the one with the visuals
cd ~/projects/MotoBat-arm && source motobat_env.sh
ros2 run motobat_hc10dt_moveit_config view_plan.py --base A --scan all --scans weld_walls --rate 0.5
ros2 run motobat_hc10dt_moveit_config view_plan.py --base B --scan all --scans weld_walls --rate 0.5
#   --scan weld (one station) or busbar / preweld / all, --view 4, --step, as above.
# What you see: each view's points appear as the arm captures it -- a sweep fills in
# line by line -- coloured by how far each point stands out toward that sensor
# (red raised, blue sunk, over that view's own range). The detection boxes from
# show_detections.py sit on the module: green found, magenta MISSED, red false alarm.
# The module shown is the scanned one, with its truth boxes. In RViz's left panel:
#   "Arm scans (captured views)"  every finished view so far
#   "Arm scan (sweep under way)"  the current sweep, as far as it has got
#   "Detections"                  untick to see the points alone
# Display points are a sample: 60,000 per view, 240,000 per slow seam sweep, out of
# 0.4-25 million each. Detection used every point.
# If it says "no scans of <stage> from base <B>", run MAKE for that stage and base.

# Terminal 2 #MAKE -- only for new scans (venv; ~1 min of scanning + a few minutes of
# detection per base and station; up to ~8 GB, so nothing else heavy alongside).
# With no --module it writes and uses a test module, data/arm_scans/weld_walls/module:
# the weld-defect demo set plus a 0.4 mm dent on each long side wall.
cd ~/projects/MotoBat-arm && source motobat_env.sh && mb-venv
PYTHONPATH=$PWD/defectgen/src systemd-run --user --scope -p MemoryMax=8G -p MemorySwapMax=0 \
    python src/motobat_hc10dt_moveit_config/scripts/scan_view_plan.py --stage all --base A B
#   --stage pre_busbar|pre_weld|post_weld|all    --base A B (each base's reachable views)
#   --module <defectgen run> --name <folder>      scan your own module instead
#   --seam-speed 25    fly the 50 mm/s seam sweeps at 25 mm/s (twice as dense along the
#                      travel). Too heavy for 16 GB: 21-25 M points per sweep.
# It prints, in the terminal only, each base's score table (TP / FN / FP per class)
# and then every defect label side by side: found or missed from A, from B, and which
# differ. The same tables are kept in data/arm_scans/weld_walls_<stage>.log only if
# you redirect: ... scan_view_plan.py --stage all > data/arm_scans/my_run.log 2>&1
# PYTHONPATH=... makes it use this folder's defectgen, i.e. main; without it the venv
# uses ../MotoBat's working copy, which may have uncommitted changes.
# 7 GB was too little for pre_weld (killed during detection, 18 Nov); 8 GB works.
# Output: data/arm_scans/<name>/base_<B>/<stage>/ (clouds.npz for RViz, detections/,
# summary.json). WATCH reads these.

## Does the robot block its own sensors? (occlusion check, ~5 min, light) ##
# The scans above put only the module in the sensors' way. This checks the arm too:
# every measured point's laser and camera paths, at the robot pose of that moment,
# against the HC10DT's links, the bracket and the other sensor. Needs the scans (MAKE).
# Step 1, system python (no venv): the robot's link poses during every capture
cd ~/projects/MotoBat-arm && source motobat_env.sh
ROS_DOMAIN_ID=45 systemd-run --user --scope -q -p MemoryMax=1G -p MemorySwapMax=0 \
    /usr/bin/python3 src/motobat_hc10dt_moveit_config/scripts/occlusion_poses.py data/reach/base_A/reach.json
# Step 2, venv: cast the rays (prints a table per station; writes data/reach/base_A/occlusion.json)
mb-venv && OMP_NUM_THREADS=2 systemd-run --user --scope -q -p MemoryMax=2G -p MemorySwapMax=0 \
    --setenv=OMP_NUM_THREADS=2 python src/motobat_hc10dt_moveit_config/scripts/occlusion_check.py \
    data/reach/base_A/occlusion_poses.json --scans data/arm_scans/weld_walls/base_A
# 18 Nov, base A: 0 of 430,434 tested points blocked at any station.

## Minimum-time inspection plan (task 2.9, ~15 min, light) ##
# Re-picks each stage's views from 1.5's candidates: only views base A can fly, sweeps
# offered at 50 / 100 / 200 mm/s, chosen by an exact integer program instead of greedy.
# Two variants per stage: the arm alone, and the arm filling only what the fixed pass misses.
# Runs from the MotoBat-arm folder. Reuses Phase 1's coverage cache (no new ray casting).
cd ~/projects/MotoBat-arm && source motobat_env.sh
# Step 1, venv: every candidate as a plan file the reach checker reads
mb-venv && PYTHONPATH=$PWD/defectgen/src python src/motobat_hc10dt_moveit_config/scripts/inspection_plan.py \
    candidates --out data/plan29/candidates
# Step 2, system python: which candidates base A reaches (~1 min)
ROS_DOMAIN_ID=45 systemd-run --user --scope -q -p MemoryMax=2G /usr/bin/python3 \
    src/motobat_hc10dt_moveit_config/scripts/view_reach.py --coverage data/plan29/candidates \
    --base 0 0.30 1.10 --mount ceiling --pad 0.10 --conveyor-lift 0.05 --keep-paths --out data/reach/cand_A
# Step 3, venv: the cover. --slack 0 keeps every class at v3's coverage; 0.01 gives up one point
# (the first --slack writes the plans; any more only print the time/coverage trade-off)
mb-venv && PYTHONPATH=$PWD/defectgen/src OMP_NUM_THREADS=2 systemd-run --user --scope -q -p MemoryMax=5G \
    --setenv=PYTHONPATH=$PWD/defectgen/src --setenv=OMP_NUM_THREADS=2 \
    python src/motobat_hc10dt_moveit_config/scripts/inspection_plan.py select \
    --reach data/reach/cand_A/reach.json --cache ../MotoBat/data/coverage/cache --out data/plan29/s1 --slack 0.01
# Step 4, system python: real moves and cycle times for a plan (~1 min); add --accel-scale 0.5 or 2
# to see how much the assumed joint accelerations matter
ROS_DOMAIN_ID=45 systemd-run --user --scope -q -p MemoryMax=2G /usr/bin/python3 \
    src/motobat_hc10dt_moveit_config/scripts/view_reach.py --coverage data/plan29/s1/arm_fixed \
    --base 0 0.30 1.10 --mount ceiling --pad 0.10 --conveyor-lift 0.05 --plan --out data/reach/p29_s1_fixed
# Step 5, venv: the coverage maps the dataset needs beside each plan (<stage>.patches.npz)
mb-venv && PYTHONPATH=$PWD/defectgen/src python src/motobat_hc10dt_moveit_config/scripts/inspection_plan.py \
    patches data/plan29/s0/arm_fixed data/plan29/s1/arm_fixed
# Does it still detect? Scan the weld-defect test module through each plan and score it
# (venv, ~5 min per plan and stage, up to 6 GB each). FIXED 1 adds the fixed pass's capture.
mb-venv && systemd-run --user --scope -q -p MemoryMax=7G --setenv=PYTHONPATH=$PWD/defectgen/src \
    python src/motobat_hc10dt_moveit_config/scripts/scan_view_plan.py --stage all --display-points 20000 \
    --variant v3 data/reach/base_A/reach.json data/coverage 0 \
    --variant s1_fixed data/reach/p29_s1_fixed/reach.json data/plan29/s1/arm_fixed 1
# 26 Nov: s1 and s0 the same on every label (post-weld 36/45 both, v3 33/45), 0 false alarms.
# 25 Nov: arm filling the fixed pass's gaps, one point under v3: 11 / 8 / 12 views,
# cycles 36.6 / 32.5 / 52.1 s (v3's plan: 61.7 / 56.5 / 76.2 s). Table in status_update 2.7.
# To watch it: with RViz open from "Arm view plan in RViz" above, in another terminal
/usr/bin/python3 src/motobat_hc10dt_moveit_config/scripts/show_view_plan.py \
    data/reach/p29_s1_fixed/reach.json --stage post_weld --name "2.9 gap-filling"

## The line in Gazebo: fixed gate, pallet, arm (task 2.6, ~3 GB, uses the GPU) ##
# A defectgen module rides a pallet under the fixed line-scan gate, indexes to the Inspector,
# and the HC10DT flies a stage's plan. Both sensors' clouds build up in the pallet's frame.
# Gazebo's sensors are geometric stand-ins (shape and timing, not measurement quality).
cd ~/projects/MotoBat-arm && source motobat_env.sh
# Once per module (venv): the module as a Gazebo model (decimated meshes, pallet, prismatic joint)
mb-venv && python src/motobat_bringup/scripts/gazebo_module.py data/arm_scans/weld_walls/module \
    --stage post_weld --out data/gazebo/models
# Terminal 1: Gazebo (GUI) + RViz (line_demo.rviz). gui:=false rviz:=false for headless.
# On the NVIDIA laptop Gazebo renders on the dGPU by itself; MOTOBAT_GZ_NVIDIA=0 to stop that.
ros2 launch motobat_bringup inspector_gazebo.launch.py world:=line
# Terminal 2: run the module through (~1.5 min). Any reach.json with --plan works, any stage.
/usr/bin/python3 src/motobat_bringup/scripts/line_demo.py \
    --reach data/reach/p29_s1_fixed/reach.json --stage post_weld --save data/gazebo/demo_post_weld
# 25 Nov, post-weld: fixed pass 4.3 s, index 1.2 s, arm 54.1 s flown = planned; both clouds
# within 0.13 mm (95 %) of the module mesh. Blue = gate cloud (tops only), orange = arm (walls too).

## Phase 3: the assembly line on ROS (tasks 3.0-3.7, mock hardware, no Gazebo) ##
# All seven arms planned by MoveIt and driven by ros2_control mock hardware:
#   S1 GP7 cells -> S1b stack press + side plates (no arm) -> S2 gate -> S3a HC10DT -> S4a GP4 carrier -> gate -> S3b HC10DT
#   -> S4b GP25 weld (laser enclosure) -> gate -> S3c HC10DT -> S5 GP4 CMC + cover
# The arms really move and really plan. The S3 inspection flights are motion only: the
# scans and detection are Phase 1's defectgen, run offline. Only S1's cameras measure on ROS.
# Everything runs from the MotoBat-arm folder with SYSTEM python (no venv) and the build:
cd ~/projects/MotoBat-arm && source motobat_env.sh && source install/local_setup.bash
colcon build --symlink-install          # once, and after changing a CMakeLists, launch or URDF
# Pick a ROS_DOMAIN_ID that no other run is using (export ROS_DOMAIN_ID=77), and cap the
# memory of every launch and job (the line is ~1 GB, a job a few hundred MB):
#   systemd-run --user --scope -p MemoryMax=10G <command>
# move_group exits with -11 (segfault) when you Ctrl-C it: harmless.

# THE EASY WAY: one station at a time, with RViz, and its test (tools/station.py). One terminal,
# no sourcing needed (it loads the ROS environment itself); Ctrl-C stops everything it started.
python3 tools/station.py s3c                      # watch the post-weld inspection flight
python3 tools/station.py s1                       # 12 cells + 2 end plates (~2.5 min with planning)
python3 tools/station.py s1 --loop --modules 2    # the camera closed loop (K 0.5); --gains 0 0 0 = open
python3 tools/station.py s1b                      # squeeze the stack, weld the side plates on while it holds
python3 tools/station.py s1b --interlock          # ... then e-stop, door, press failure and plate loading in mid-weld, and the logic check (~1.5 min)
python3 tools/station.py s2 --stage pre_busbar    # the fixed gate: scan + detect a module, scored (venv)
python3 tools/station.py s3b --scan               # flight, then scan + detect through S3b's plan (~5 min, 8 GB)
python3 tools/station.py s4a                      # busbar carrier
python3 tools/station.py s4b --interlock          # the welds, then e-stop, guard breach and door request in mid-job, and the logic check (~2.5 min)
python3 tools/station.py s5                       # CMC and cover
python3 tools/station.py line --pallets 2         # all eight stops, pallets indexed through (assembly only)
#   --no-rviz headless   --repeat N   --mem 10G   --domain 77   (python3 tools/station.py -h for all)
#   logs: data/stations/<station>/
# One station per command (a | between two is a shell pipe, not "or").
# RViz shows the whole line's equipment (conveyor, the three gates, frames, laser enclosure), a pallet
# parked at the station with the module as it arrives (and as it leaves once the job succeeds), the arm,
# and in green, half see-through, the parts its planning scene holds. S4b draws the beam and the welds.
# The module is a clean defectgen module (data/stations/module_clean, made once, ~20 s) cut to ~22k
# triangles for display by tools/module_meshes.py; scanning always uses the full meshes.
# S3 draws the scanner's laser line on the module and colours the surface it has passed over by height (blue up to
# 94 mm, green to red from there to 106 mm). The arm scans only what the fixed gates before it miss, so the middle of
# the top stays bare. This is a picture of a clean module: real scans and detection are defectgen's (--scan), offline.

# One station alone, in RViz (Terminal 1), then its check (Terminal 2, PASS/FAIL at the end):
ros2 launch motobat_gp7_moveit_config demo.launch.py            # S1 GP7 (use_rviz:=false headless)
ros2 run motobat_gp7_moveit_config placer_check.py              #   12 cells + end plates, every pose
ros2 run motobat_gp7_moveit_config s1_vision_cycle.py           #   with the two cameras (--seed, --out)
ros2 launch motobat_gp4_moveit_config demo.launch.py station:=s4a   # or station:=s5
ros2 run motobat_gp4_moveit_config gp4_check.py --station s4a
ros2 launch motobat_gp25_moveit_config demo.launch.py           # S4b GP25 + laser scanner
ros2 run motobat_gp25_moveit_config welder_check.py             #   24 holds, scanner times

# The whole line in one ROS graph (task 3.7). Terminal 1:
ros2 launch motobat_bringup line.launch.py jobs:=true rviz:=true
#   stations:=s1,s3a     only these (comma list; default all eight; s4b without s3b welds at the taught points)
#   jobs:=true           a StationJob action server per station (needed by line_cycle)
#   rviz:=true           RViz: every started station's arm and planning scene, the line's equipment
#                        and the pallets line_cycle moves (line_scene.py)
#   park:=s3a            with rviz: a pallet and module parked at these stations' stops
# Terminal 2, once every move_group is up (~10 s; `ros2 action list` shows /<st>/station_job):
ros2 run motobat_coordination line_check.py          # controllers, TF = line model, all arms jog at once
ros2 run motobat_coordination line_cycle.py --pallets 2 --out data/line/cycle.json
#   --pallets N          pallets run live through all eight stops (~4.5 min wall each)
#   --replay-pallets 12  then the same rules in machine time, from the measured job times
# Prints the line cycle per module at 18 and 12 m/min against the 59 s takt, the bottleneck and
# each station's share. 29 Nov: 57.3 s at 18 m/min, bottleneck S3c 53.7 s.
# The S3 cells fly data/reach/p29_s1_fixed_band/reach.json (2.9's plan, transits held within
# +-0.9 m of the stop). After a fresh clone, make it (system python, ~2 min; needs 2.9's
# data/plan29, see "Minimum-time inspection plan" above):
/usr/bin/python3 src/motobat_hc10dt_moveit_config/scripts/view_reach.py --coverage data/plan29/s1/arm_fixed \
    --base 0 0.30 1.10 --mount ceiling --pad 0.10 --conveyor-lift 0.05 --plan --keep-paths --band 0.9 \
    --out data/reach/p29_s1_fixed_band

# Layout: is every station far enough from the next? (3.0; light, no ROS graph needed)
xacro src/motobat_description/urdf/motobat_line.urdf.xacro -o /tmp/line.urdf
/usr/bin/python3 src/motobat_description/scripts/layout_check.py --verify /tmp/line.urdf   # no link in a fixture
#   and every drawn shape stays inside its collision boxes (~40 s)
/usr/bin/python3 src/motobat_description/scripts/layout_check.py --stops /tmp/line.urdf --plot data/layout/line_layout.png   # ~1 min
#   every neighbour >= 0.10 m apart, the two laser cells and all three gates included
~/motobat/venv/bin/python analysis/scanner_head.py           # the GP25's laser head, measured from Yaskawa's drawings
~/motobat/venv/bin/python tools/line_cad.py                  # redraw the line's own parts (STEP + STL); name one to redraw only that
# ...and on what the arms really did: record the line while line_cycle runs (Terminal 3,
# stop it with Ctrl-C after line_cycle ends; it saves on Ctrl-C or SIGTERM), then sweep:
ros2 run motobat_coordination record_joint_states.py --out data/layout/executed.npz
/usr/bin/python3 src/motobat_description/scripts/executed_envelopes.py --urdf /tmp/line.urdf
# PASS = every neighbour >= 0.10 m apart and no arm near another station's fixtures.

# The S1 closed loop (3.4, 3.6): place a cell, measure it, correct the next. One terminal,
# stops by itself, writes data/loop/<label>.json (~10 min for 3 modules):
ros2 launch motobat_coordination s1_loop.launch.py gains:="[0.5,0.5,0.5]" modules:=3 label:=closed_k05
#   gains:="[0,0,0]"     open loop            seed:=N      another random draw
#   pipeline:=false      measure inside each placement (default true: while the next is picked)
#   bag:=data/latency/run1   record the latency topics (rosbag2, MCAP), then:
ros2 run motobat_coordination latency_report.py data/latency/run1
ros2 run motobat_coordination loop_report.py data/loop/open.json data/loop/closed_k05.json --plot data/loop/loop.png
# RMW and QoS bench (two processes; --best-effort, --size, --count): latency_bench.py --role pub|sub

# Reject / rework decisions on the 1.7 dataset (3.4 refine; reads ~/projects/MotoBat/data/dataset):
ros2 run motobat_coordination decision_check.py              # --credit data/decision/weld_counterfactual.json

# Safety (3.5, 3.5b; numpy, no ROS graph unless marked):
ros2 run motobat_safety ssm_design.py --cell s3a --plot data/safety/ssm_design.png   # scanner fields
ros2 run motobat_safety ssm_sim.py --reach data/reach/p29_s1_fixed_band/reach.json --plot data/safety/ssm_sim.png
ros2 run motobat_safety laser_interlock.py                   # laser door/shutter logic of S4b and S1b, all event sequences
ros2 run motobat_safety interlock_live.py s1b                # the same on the running station (stations:=s1b jobs:=true); also s4b
ros2 topic pub --once -w 1 /s1b/safety_event std_msgs/msg/String "{data: estop_press}"   # by hand; then estop_release, reset
ros2 topic pub --once -w 1 /s1b/load_plates std_msgs/msg/Int32 "{data: 100}"             # a person loads 100 side plates a side from outside
~/motobat/venv/bin/python analysis/s1b_check.py             # S1b: nothing overlaps; laser light out of the plate channels (~30 s)
ros2 run motobat_safety pl_estimate.py                       # ISO 13849-1 performance level estimate
ros2 run motobat_safety pfl_compare.py --cycle data/line/cycle.json   # force limiting vs SSM, line cycle
# SSM live on ROS (S3a slows and stops on its path when a simulated person walks in):
ros2 launch motobat_bringup line.launch.py stations:=s3a jobs:=true      # Terminal 1
ros2 run motobat_safety ssm_live.py                                      # Terminal 2, 7 runs, ~6 min
# Tests (light): with ROS sourced, the launch_testing plugin must be off
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q src/motobat_coordination/test src/motobat_safety/test

## If RViz shows old markers or an old point cloud ##
# Something from an earlier run is still publishing. Find it and stop it.
pgrep -af "show_module.py|show_scan.py"
pkill -f show_module.py
pkill -f show_scan.py
