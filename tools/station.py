#!/usr/bin/python3
"""Run and watch ONE station of the line on its own, and test it. (2 Dec 2026)

    python3 tools/station.py <station> [options]          from the MotoBat-arm folder, any terminal

    station   robot          what it does                                 its test
    s1        GP7            12 cells + 2 end plates on a pallet          the placement job; --loop: the
                                                                          camera closed loop (3.4)
    s1b       (none)         squeezes the stack, welds the side         the job: press, side plates, 4 seams;
                             plates on while it holds                     --interlock: its laser safety,
                                                                          live and as logic (3.5b)
    s2        (none)         fixed line-scan gate, the module passes      scan the module with the Ranger3
                             under it                                     model and detect (defectgen)
    s3a/b/c   HC10DT         inspection flight, pre-busbar / pre-weld /   the flight; --scan: scan a module
                             post-weld                                    through that plan and detect
    s4a       GP4            places the busbar carrier                    the placement job
    s4b       GP25           laser welds 24 seams in the enclosure        the weld job; --interlock: its
                                                                          laser safety, live and as logic (3.5b)
    s5        GP4            places the CMC and the cover                 the placement job
    line      all eight      pallets through every station (line_cycle)   the line cycle against the takt

One station per run: to try two, run the script twice (not "s4a | s5", which is a shell pipe).

Robot stations (s1, s3*, s4*, s5) bring up that station exactly as the line runs it
(line.launch.py stations:=<st> jobs:=true), with RViz showing the whole line's equipment, a pallet
parked at the station with the module as it arrives there (and as it leaves, once the job is done),
the parts the arm places (green, its planning scene), at S4b the laser beam and the welds, and at S3 the
scanner's laser line with the surface it has passed over, coloured by height. Then the station's job runs
(--repeat N times) and prints the motion, process and wall time. RViz stays open until Ctrl-C,
which stops everything this script started. --no-rviz runs headless and exits when done.

The inspection stations' scans and detection (s2, s3* --scan) are Phase 1's defectgen, run in the
venv with the frozen sensor models: heavy (a few minutes and up to ~8 GB). On the line itself the S3
arms fly their real paths and RViz draws their laser on a clean module, but no scan is taken or judged
there yet (see WORKFLOW.md, Phase 3).

Every process runs under a memory cap (--mem, default 10G), in its own process group, and writes
its log to data/stations/<station>/. Set --domain to keep away from another ROS run (default 77).

Examples
    python3 tools/station.py s3c                      # watch the post-weld inspection flight
    python3 tools/station.py s1 --repeat 2            # two modules' worth of cell placement
    python3 tools/station.py s1 --loop --modules 2    # the camera loop, K = 0.5, in RViz
    python3 tools/station.py s1 --loop --gains 0 0 0  # open loop, to compare
    python3 tools/station.py s1b                      # the press and the side plates
    python3 tools/station.py s1b --interlock          # ... then e-stop, door and press failure in mid-weld
    python3 tools/station.py s2 --stage pre_weld      # the gate's scan + detection, scored
    python3 tools/station.py s3b --scan               # scan + detect through S3b's plan (~5 min)
    python3 tools/station.py s4b --interlock          # weld job, then e-stop, guard breach and door request in mid-job
    python3 tools/station.py line --pallets 2         # the whole line (assembly; no scanning)
"""
import argparse
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
VENV_PY = Path.home() / 'motobat/venv/bin/python'
ROBOT = {'s1': 'GP7', 's1b': 'press unit', 's3a': 'HC10DT', 's3b': 'HC10DT', 's3c': 'HC10DT', 's4a': 'GP4', 's4b': 'GP25', 's5': 'GP4'}
STAGE = {'s1': 'pre_busbar', 's1b': 'pre_busbar', 's3a': 'pre_busbar', 's4a': 'pre_busbar', 's3b': 'pre_weld', 's4b': 'pre_weld',
         's3c': 'post_weld', 's5': 'post_weld'}
PLAN_REACH = REPO / 'data/reach/p29_s1_fixed_band/reach.json'     # what the S3 cells fly (station_server.py)
PLAN_DIR = REPO / 'data/plan29/s1/arm_fixed'
VIS_MODULE = REPO / 'data/stations/module_clean'                   # the defect-free module RViz builds up
STARTED = []                                                       # process groups to stop on exit
FOREGROUND = []                                                    # run()'s jobs, stopped on exit as well


def ros_env():
    """Re-run this script with the project's ROS environment if it is not loaded yet."""
    if os.environ.get('MOTOBAT_STATION_ENV') == '1':
        return
    if not (REPO / 'install/local_setup.bash').exists():
        sys.exit('no install/: build first (cd ~/projects/MotoBat-arm && colcon build --symlink-install)')
    cmd = (f'source {shlex.quote(str(REPO))}/motobat_env.sh >/dev/null 2>&1 && '
           f'source {shlex.quote(str(REPO))}/install/local_setup.bash && '
           f'MOTOBAT_STATION_ENV=1 exec /usr/bin/python3 {shlex.quote(str(Path(__file__).resolve()))} "$@"')
    os.execvp('bash', ['bash', '-c', cmd, 'station.py', *sys.argv[1:]])


def NO_SIGNALS():
    # rclpy's own handlers replace ours and the script then dies on Ctrl-C without stopping what it
    # started (2 Dec): keep the signals here, where stop_all() runs
    from rclpy.signals import SignalHandlerOptions
    return SignalHandlerOptions.NO


def interrupt(*_):
    raise KeyboardInterrupt


def capped(cmd, mem):
    return ['systemd-run', '--user', '--scope', '-q', '-p', f'MemoryMax={mem}', '-p', 'MemorySwapMax=0', *cmd]


def start(cmd, log, mem, env=None):
    """A background process group (ros2 launch ...), logged; stopped by stop_all()."""
    log.parent.mkdir(parents=True, exist_ok=True)
    f = open(log, 'w')
    p = subprocess.Popen(capped(cmd, mem), stdout=f, stderr=subprocess.STDOUT, start_new_session=True,
                         cwd=REPO, env=env)
    STARTED.append(p)
    return p


def run(cmd, mem, env=None, log=None):
    """A foreground job, output to the terminal (and tee'd to log); returns its exit code."""
    print(f'\n$ {" ".join(shlex.quote(c) for c in cmd)}\n', flush=True)
    if log is None:
        p = subprocess.Popen(capped(cmd, mem), cwd=REPO, env=env)
        FOREGROUND.append(p)                     # stopped by stop_all() too: a signal to this script alone
        return p.wait()                          # (not the terminal's Ctrl-C) used to leave it running (3 Dec)
    log.parent.mkdir(parents=True, exist_ok=True)
    with open(log, 'w') as f:
        p = subprocess.Popen(capped(cmd, mem), cwd=REPO, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True)
        FOREGROUND.append(p)
        for line in p.stdout:
            sys.stdout.write(line)
            f.write(line)
        return p.wait()


def stop_all():
    for p in FOREGROUND:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    for p in STARTED:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    t = time.time() + 8
    while time.time() < t and any(p.poll() is None for p in STARTED + FOREGROUND):
        time.sleep(0.2)
    for p in FOREGROUND:
        if p.poll() is None:
            p.kill()
    for p in STARTED:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def hold(rviz, what):
    if not rviz:
        return
    print(f'\n{what}\nRViz stays open: look around (drag to orbit, scroll to zoom). Ctrl-C here stops everything.',
          flush=True)
    try:
        while any(p.poll() is None for p in STARTED):
            time.sleep(0.5)
        print('the launch ended by itself (RViz closed?)')
    except KeyboardInterrupt:
        pass


def venv_env():
    env = dict(os.environ, PYTHONPATH=str(REPO / 'defectgen/src'))
    if not VENV_PY.exists():
        sys.exit(f'no venv at {VENV_PY}: the inspection steps need it (defectgen, Open3D)')
    return env


def vis_module(a):
    """The module drawn on the pallets in RViz: a clean defectgen module and light display copies of its
    part meshes, made once (~20 s, venv). Returns the launch argument, or [] without RViz."""
    if not a.rviz:
        return []
    if not (VIS_MODULE / 'vis/post_weld/cover.stl').exists():
        print(f'making the module RViz draws, once: {VIS_MODULE} (defect-free; ~20 s)', flush=True)
        env, log = venv_env(), REPO / 'data/stations/module_clean.log'
        if run([str(VENV_PY), '-m', 'defectgen', '--out', str(VIS_MODULE)], a.scan_mem, env=env, log=log) or \
                run([str(VENV_PY), str(REPO / 'tools/module_meshes.py'), str(VIS_MODULE)], a.scan_mem, env=env, log=log):
            print('  (failed: the module is drawn as a box instead)')
            return []
    return [f'module:={VIS_MODULE}']


# --- robot stations ------------------------------------------------------------------------------
def robot_station(a, out):
    st = a.station
    import rclpy
    from rclpy.action import ActionClient
    from motobat_interfaces.action import StationJob

    if st.startswith('s3') and not PLAN_REACH.exists():
        sys.exit(f'{PLAN_REACH} is missing: the S3 cells fly it. Make it first (WORKFLOW.md, Phase 3, '
                 '"The whole line in one ROS graph": the view_reach.py --band 0.9 command)')
    launch = ['ros2', 'launch', 'motobat_bringup', 'line.launch.py', f'stations:={st}', 'jobs:=true',
              f'rviz:={"true" if a.rviz else "false"}', f'park:={st}', *vis_module(a)]
    print(f'{st} ({ROBOT[st]}): starting it as the line runs it; log {out / "launch.log"}', flush=True)
    start(launch, out / 'launch.log', a.mem)
    rclpy.init(signal_handler_options=NO_SIGNALS())
    node = rclpy.create_node('station_test')
    client = ActionClient(node, StationJob, f'/{st}/station_job')
    t0 = time.time()
    if not client.wait_for_server(timeout_sec=120):
        sys.exit(f'/{st}/station_job did not come up in 120 s: see {out / "launch.log"}')
    print(f'up after {time.time() - t0:.0f} s', flush=True)
    time.sleep(2.0 if a.rviz else 0.5)          # let RViz load the models before the arm moves
    ok_all = True
    for i in range(a.repeat):
        goal = StationJob.Goal(module_id=f'test_{i + 1}', stage=STAGE[st])
        phases = []
        fut = client.send_goal_async(goal, feedback_callback=lambda fb: (
            phases.append(fb.feedback.phase), print(f'  ... {fb.feedback.phase}', flush=True)))
        rclpy.spin_until_future_complete(node, fut)
        gh = fut.result()
        if not gh.accepted:
            print('goal rejected'); ok_all = False; break
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(node, rf)
        r = rf.result().result
        ok_all &= r.ok
        print(f'job {i + 1}/{a.repeat} ({goal.stage}): {"OK" if r.ok else "FAILED"}  motion {r.motion_s:.1f} s + '
              f'process {r.process_s:.1f} s = {r.motion_s + r.process_s:.1f} s machine time '
              f'({r.wall_s:.1f} s wall with planning); {r.moves} moves, {r.fallbacks} re-planned round an obstacle'
              + (f'\n    {r.message}' if r.message else ''), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    verdict = f'{st}: station job {"OK" if ok_all else "FAILED"}'
    if st in ('s1b', 's4b') and a.interlock:
        rc = run(['ros2', 'run', 'motobat_safety', 'interlock_live.py', st], a.mem, log=out / 'interlock_live.log')
        rc |= run(['ros2', 'run', 'motobat_safety', 'laser_interlock.py', st], a.mem, log=out / 'interlock.log')
        ok_all &= rc == 0
        verdict += f'; interlock check {"PASS" if rc == 0 else "FAIL"}'
    if st.startswith('s3') and a.scan:
        rc = inspect_s3(a, out)
        ok_all &= rc == 0
        verdict += ('; scan + detection ran (its scores are above: found / missed / false alarms, not a pass mark)'
                    if rc == 0 else '; scan + detection FAILED (see scan.log)')
    hold(a.rviz, verdict)
    return 0 if ok_all else 1


def inspect_s3(a, out):
    st, stage = a.station, STAGE[a.station]
    print(f'\n{st}: scanning a module through its plan ({stage}) and detecting: venv, a few minutes, up to ~8 GB')
    cmd = [str(VENV_PY), 'src/motobat_hc10dt_moveit_config/scripts/scan_view_plan.py', '--stage', stage,
           '--display-points', '20000', '--variant', f'{st}_band', str(PLAN_REACH), str(PLAN_DIR), '1' if a.with_fixed else '0']
    if a.module:
        cmd += ['--module', str(a.module)]
    return run(cmd, a.scan_mem, env=venv_env(), log=out / 'scan.log')


# --- s1 closed loop ------------------------------------------------------------------------------
def s1_loop(a, out):
    label = a.label or ('open' if not any(a.gains) else f'station_k{a.gains[0]:g}')
    cmd = ['ros2', 'launch', 'motobat_coordination', 's1_loop.launch.py',
           f'gains:=[{",".join(str(g) for g in a.gains)}]', f'modules:={a.modules}', f'label:={label}',
           f'seed:={a.seed}', f'use_rviz:={"true" if a.rviz else "false"}', f'out:={REPO / "data/loop"}']
    print('S1 camera loop: each cell is placed, the stack camera measures it, the next cell is corrected.\n'
          f'Stops by itself after {a.modules} module(s) of 12 cells (~4 min each); result data/loop/{label}.json')
    rc = run(cmd, a.mem, log=out / f'loop_{label}.log')
    print(f'\nsummary line above ("after the first 6": out of tolerance among the settled cells); '
          f'compare runs: ros2 run motobat_coordination loop_report.py data/loop/open.json data/loop/{label}.json')
    return rc


# --- s2 gate -------------------------------------------------------------------------------------
def s2_gate(a, out):
    env = venv_env()
    module = a.module or (REPO / 'data/stations/module')
    if not (module / 'module.json').exists() and not any(module.glob('*.labels.json')):
        print(f'making a test module once: {module} (every defect class at real-line sizes)')
        rc = run([str(VENV_PY), '-m', 'defectgen', '--out', str(module), '--demo-defects', 'realistic'], a.scan_mem, env=env)
        if rc:
            return rc
    print(f'\nS2: the module passes under the fixed Ranger3 line-scan ({a.stage}), then detection scores it')
    rc = run([str(VENV_PY), '-m', 'defectgen.scan', str(module), '--stage', a.stage, '--sensor', 'line_scan'],
             a.scan_mem, env=env, log=out / f'scan_{a.stage}.log')
    if rc:
        return rc
    rc = run([str(VENV_PY), '-m', 'defectgen.detect', str(module), '--stage', a.stage], a.scan_mem, env=env,
             log=out / f'detect_{a.stage}.log')
    if rc or not a.rviz:
        return rc
    print('\nshowing it: the module, the line-scan cloud on it, and the detection boxes')
    start(['rviz2', '-d', str(REPO / 'src/motobat_description/rviz/defects.rviz')], out / 'rviz.log', a.mem)
    time.sleep(3)
    show = REPO / 'src/motobat_description/scripts'
    start(['/usr/bin/python3', str(show / 'show_module.py'), str(module), '--stage', a.stage, '--hide', 'cover', 'cmc',
           '--scan', str(module / f'scans/{a.stage}_line_scan.npz')], out / 'show_module.log', a.mem)
    start(['/usr/bin/python3', str(show / 'show_detections.py'), str(module), '--stage', a.stage],
          out / 'show_detections.log', a.mem)
    hold(True, 'S2: green = found, magenta = missed, red = false alarm (Detections display)')
    return 0


# --- the whole line ------------------------------------------------------------------------------
def whole_line(a, out):
    if not PLAN_REACH.exists():
        sys.exit(f'{PLAN_REACH} is missing (see WORKFLOW.md, Phase 3)')
    start(['ros2', 'launch', 'motobat_bringup', 'line.launch.py', 'jobs:=true', f'rviz:={"true" if a.rviz else "false"}',
           *vis_module(a)], out / 'launch.log', a.mem)
    print('all eight stations starting (~15 s); then line_cycle indexes the pallets through')
    import rclpy
    from rclpy.action import ActionClient
    from motobat_interfaces.action import StationJob
    rclpy.init(signal_handler_options=NO_SIGNALS())
    node = rclpy.create_node('station_wait')
    for st in ROBOT:
        if not ActionClient(node, StationJob, f'/{st}/station_job').wait_for_server(timeout_sec=120):
            sys.exit(f'/{st}/station_job did not come up: see {out / "launch.log"}')
    node.destroy_node()
    rclpy.try_shutdown()
    time.sleep(2)
    rc = run(['ros2', 'run', 'motobat_coordination', 'line_cycle.py', '--pallets', str(a.pallets),
              '--out', str(REPO / 'data/line/cycle_station.json')], a.mem, log=out / 'line_cycle.log')
    hold(a.rviz, 'line: done (the pallets have left the line)')
    return rc


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0], epilog=__doc__.split('Examples', 1)[1],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('station', choices=['s1', 's1b', 's2', 's3a', 's3b', 's3c', 's4a', 's4b', 's5', 'line'])
    ap.add_argument('--no-rviz', dest='rviz', action='store_false', help='headless; exit when the test is done')
    ap.add_argument('--repeat', type=int, default=1, help='run the station job this many times (robot stations)')
    ap.add_argument('--mem', default='10G', help='memory cap for ROS processes (default 10G)')
    ap.add_argument('--domain', type=int, default=77, help='ROS_DOMAIN_ID (default 77)')
    g = ap.add_argument_group('s1')
    g.add_argument('--loop', action='store_true', help='the camera closed loop instead of the line job')
    g.add_argument('--modules', type=int, default=1, help='--loop: modules of 12 cells')
    g.add_argument('--gains', type=float, nargs=3, default=[0.5, 0.5, 0.5], metavar=('KX', 'KY', 'KYAW'),
                   help='--loop: I-law gains (0 0 0 = open loop)')
    g.add_argument('--seed', type=int, default=0, help='--loop: random draw')
    g.add_argument('--label', default=None, help='--loop: result name under data/loop/')
    g = ap.add_argument_group('s2 and s3a/b/c inspection (defectgen, venv)')
    g.add_argument('--stage', default='pre_busbar', choices=['pre_busbar', 'pre_weld', 'post_weld'],
                   help='s2: the stage the module is at (S2 is before S3a; gates of the same kind before S3b, S3c)')
    g.add_argument('--scan', action='store_true', help='s3a/b/c: after the flight, scan + detect through its plan')
    g.add_argument('--with-fixed', action='store_true', help='--scan: add the fixed line-scan capture (fixed+arm)')
    g.add_argument('--module', type=Path, default=None, help='a defectgen --out directory to inspect')
    g.add_argument('--scan-mem', default='8G', help='memory cap for scanning and detection (default 8G)')
    g = ap.add_argument_group('s1b, s4b')
    g.add_argument('--interlock', action='store_true', help='also check the laser interlock logic (3.5b)')
    g = ap.add_argument_group('line')
    g.add_argument('--pallets', type=int, default=2, help='pallets through the whole line')
    a = ap.parse_args()
    ros_env()
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    os.chdir(REPO)
    out = REPO / 'data/stations' / a.station
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):    # set explicitly: a background start ignores SIGINT
        signal.signal(sig, interrupt)
    try:
        if a.station == 's2':
            rc = s2_gate(a, out)
        elif a.station == 'line':
            rc = whole_line(a, out)
        elif a.station == 's1' and a.loop:
            rc = s1_loop(a, out)
        else:
            rc = robot_station(a, out)
    except KeyboardInterrupt:
        rc = 130
    finally:
        stop_all()
    sys.exit(rc)


if __name__ == '__main__':
    main()
