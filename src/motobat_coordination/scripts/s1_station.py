#!/usr/bin/python3
"""Station 1 as a CorrectionCmd action server: place cell k with an offset, return its measured
error. (task 3.4)

    goal    module_id, cell_index (1..12), dx, dy, dyaw (m, rad: the correction loop's u_k)
    result  placed, measured_error = e_k (m, rad), message = JSON with the simulation's truth
    feedback picking -> placing -> measuring
    also publishes  /s1/defect_report  (motobat_interfaces/DefectReport, stage s1_placement)

For each goal, the station (all of it simulated, all of it in this node so the loop only ever sees
what a real station would report):
  1. the cell buffer turns the wanted cell to the pick point (cell_buffer.py, 1 Jan 2027: the twelve cells
     of a module are measured for thickness first and placed in the order that lets thick and thin cancel);
     it stands there at a random pose, with a can height dz off nominal (+-0.3 mm, A);
  2. the infeed point laser reads that height (sigma 5 um, A); the infeed camera locates the cell;
  3. the GP7 (MoveIt, Pilz; OMPL if a straight joint move is blocked) picks it at the located pose
     and places it at nominal + (dx, dy, dyaw);
  4. where it really lands: the command composed with the gripper's TCP calibration error (A,
     constant: what the loop exists to remove), the grasp (self-centring jaws, A) and the GP7's
     repeatability (S: +-0.03 mm); it seats with dz + N(0, 20 um) (A) above nominal;
  5. the stack camera measures it; the parallax of its raised top is removed with the laser's dz
     (cellvision.locate.parallax_correct). e_k = corrected measurement - nominal.
A new module_id starts a new module: the placed parts are cleared and end plate A is picked from its
precision nest and placed (executed); after cell 12, end plate B (refine pass, 27 Nov; until then
end plate A was only declared in place). The stack is squeezed at the next stop, S1b, and there every cell
ends up where the thicknesses put it, not where the GP7 did (stack_press.py, 1 Jan 2027). This node works
out what S1b will make of its stack: the cell-12 result's message carries 'press' (the true errors before
and after, and the force). Simplification: the cells are placed at their final pitch; a real stack starts about 5.5 mm
longer, with its pads not squeezed yet. The loop's measurements are all from before the press. End plates are not measured. The gripper's errors carry across modules, as on a
real line (k runs across modules).

Parameters (ros2 param): seed, tcp_error [mm, mm, deg], dz_spread, laser_sd, seat_sd, thickness_sd (mm;
0.167 reads the sellers' +-0.5 as 3 sigma, A); order_cells (true; false = as they arrive, to compare);
image_mode 'roi' | 'full' (the stack camera's image on /s1/stack_camera/image: the measured window, or
a whole 2448 x 2048 mono16 frame, 10 MB, the window pasted in), image_reliable (QoS).

Pipelined (refine pass, group 4; parameter pipeline, default true): the result returns once the
stack camera has CAPTURED cell k (the arm is free to go: on a real station the GP7 leaves the stack
as the image is taken); locating it and publishing the DefectReport run on a worker thread while the
GP7 picks cell k+1. The place command is taken from the newest /s1/correction at the moment the arm
starts toward the place pose (the goal's dx, dy, dyaw only until the first correction arrives), so
cell k's measurement still reaches cell k+1 whenever it is ready before that; the result's message
says which cell's correction was applied and how old it was (u_from, u_age_s). pipeline false: the
measurement inside the goal, as in 3.4. The stack camera's noise has its own random stream (seed+1)
in both modes, so the worker thread does not reorder the station's other draws.

Latency (task 3.6): the stack image and its DefectReport carry the CAPTURE time in header.stamp:
the moment the image exists (rendering is simulation cost, not a camera's), so stamp -> receipt is
processing + transport, measured in rosbag2.
"""
import json
import math
import sys
import queue
import threading
from pathlib import Path

import numpy as np
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import Image

from motobat_interfaces.action import CorrectionCmd
from motobat_interfaces.msg import DefectReport, KeyValue, Measurement

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'motobat_gp7_moveit_config' / 'scripts'))
sys.path.insert(0, str(HERE.parents[2]))                     # repo root: cellvision
import placer_check as P  # noqa: E402
import stack_press as SP  # noqa: E402
from cell_buffer import CellBuffer  # noqa: E402
from cellvision import calib as CC  # noqa: E402
from cellvision import locate as Lo  # noqa: E402
from cellvision import scenes as SC  # noqa: E402
from cellvision.camera import render  # noqa: E402

JAW_SD, JAW_YAW_SD = 0.02, math.radians(0.05)   # mm, rad (A)
REPEAT_SD = 0.01                                # mm per axis (S-derived: GP7 +-0.03 mm, ISO 9283)
INFEED_SPREAD, INFEED_YAW = 5.0, math.radians(3.0)
POS_TOL, YAW_TOL = 0.20, 0.10                   # mm, deg (A, detect.yaml cell.pos_tol / yaw_tol)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class S1Station(Node):
    def __init__(self):
        super().__init__('s1_station')
        self.declare_parameter('seed', 0)
        self.declare_parameter('tcp_error', [0.05, 0.15, 0.10])     # mm, mm, deg (A)
        self.declare_parameter('dz_spread', 0.3)                    # mm (A)
        self.declare_parameter('laser_sd', 0.005)                   # mm (A)
        self.declare_parameter('seat_sd', 0.02)                     # mm (A)
        self.declare_parameter('thickness_sd', 0.5 / 3)             # mm (A)
        self.declare_parameter('order_cells', True)
        self.declare_parameter('image_mode', 'roi')
        self.declare_parameter('image_reliable', True)
        self.declare_parameter('pipeline', True)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.rng = np.random.default_rng(g('seed'))
        self.rng_cam = np.random.default_rng(g('seed') + 1)        # the stack camera's noise (worker thread)
        # the cell buffer's thicknesses have their own stream: the other draws stay as they were
        self.buffer = CellBuffer(np.random.default_rng(g('seed') + 2), g('thickness_sd'), ordered=bool(g('order_cells')))
        self.away, self.swap_s = 0.0, 0.0                          # s: arm away from the buffer; the buffer's last exchange
        self.pipeline = bool(g('pipeline'))
        te = g('tcp_error')
        self.tcp_error = (te[0], te[1], math.radians(te[2]))
        self.dz_spread, self.laser_sd, self.seat_sd = g('dz_spread'), g('laser_sd'), g('seat_sd')

        self.mv = P.Check(name='s1_station_moveit')                 # spun by hand, never by the executor
        self.x0, self.d = P.station()
        self.top = P.LC.PALLET_TOP
        self.cam_in, self.cam_st = SC.infeed_camera(), SC.stack_camera()
        self.Z = SC.CAMERA_Z - SC.CELL_TOP
        self.H_in, _ = CC.calibrate(self.cam_in, SC.CELL_TOP, SC.INFEED, rng=self.rng)
        self.H_st, _ = CC.calibrate(self.cam_st, SC.CELL_TOP, (0.0, 0.0), rng=self.rng, n=(37, 17))
        self.mv.apply(world=[P.box('pallet', (0.405, 0.201, 0.020), (self.x0, 0.0, self.top - 0.010)),
                             P.box('cooling_plate', (0.355, 0.151, 0.004), (self.x0, 0.0, self.top + 0.002))] + P.pallet_pins(self.x0, self.top))
        self.module, self.stack, self.placed = None, [], []
        self.lock = threading.Lock()
        self.pub = self.create_publisher(DefectReport, '/s1/defect_report', 10)
        self.image_mode = g('image_mode')
        rel = ReliabilityPolicy.RELIABLE if g('image_reliable') else ReliabilityPolicy.BEST_EFFORT
        self.img_pub = self.create_publisher(Image, '/s1/stack_camera/image', QoSProfile(depth=5, reliability=rel))
        self.u_latest = None                                         # (u mm, mm, deg; answers (module, cell); received t)
        self.create_subscription(Vector3Stamped, '/s1/correction', self.on_correction, 10,
                                 callback_group=ReentrantCallbackGroup())
        self.jobs = queue.Queue()                                    # measurements, in placing order
        threading.Thread(target=self.measure_worker, daemon=True).start()
        self.server = ActionServer(self, CorrectionCmd, 'correction_cmd', self.execute,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info('S1 station ready: cameras calibrated, scene loaded')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_correction(self, m):
        module, _, cell = m.header.frame_id.rpartition('/cell')
        self.u_latest = ((m.vector.x, m.vector.y, m.vector.z), (module, int(cell)), self.now())

    def measure_worker(self):
        while True:
            self.measure(*self.jobs.get())

    # --- one module ---------------------------------------------------------------------------
    def new_module(self, module_id):
        """Clear the last module and place end plate A (executed: precision nest, no camera)."""
        if self.placed:
            self.mv.apply(remove=self.placed)
        self.placed, self.stack, self.module = [], [], module_id
        self.buffer.start_module()
        return self.place_end_plate('A')

    def place_end_plate(self, which):
        """Pick an end plate from its precision nest and place it at its end of the module (A or B).
        Returns the motion time. End plates are not measured by the stack camera (A: nest-located)."""
        ep = P.LC.PARTS['end_plate']
        up = P.LC.ASSUMED['approach']
        above = lambda p: (p[0], p[1], p[2] + up)  # noqa: E731
        mx, my, mz = P.LC.ASSUMED['magazine']['end_plate']
        pick = (self.x0 + mx, -self.d + my, self.top + mz)
        sign = -1.0 if which == 'A' else 1.0
        place = (self.x0 + sign * P.LC.END_PLATE_X, 0.0, self.top + 0.105)
        name = f'end_plate_{which}'
        pick_yaw, place_yaw = self.yaw_for(pick, math.pi, up), self.yaw_for(place, math.pi, up)
        t = 0.0
        for planner, p, yaw, action in (('PTP', above(pick), pick_yaw, None), ('LIN', pick, pick_yaw, 'attach'),
                                        ('LIN', above(pick), pick_yaw, None), ('PTP', above(place), place_yaw, None),
                                        ('LIN', place, place_yaw, 'detach'), ('LIN', above(place), place_yaw, None)):
            good, dur = self.move(p, yaw, planner)
            if not good:
                self.get_logger().error(f'{name}: {planner} move failed')
            t += dur
            if action == 'attach':
                self.mv.apply(attach=self.mv.attached(name, ep))
            if action == 'detach':
                self.mv.apply(detach=name)
                self.mv.apply(world=[P.placed_box(name, ep, place)])
                self.placed.append(name)
        return t

    def press_stack(self):
        """What S1b's press makes of this stack: x and yaw change, y and height stay. Returns a summary."""
        placed = np.array(self.stack)                                # x, y, yaw, dz per cell
        nominal = np.array([SC.nominal_x(k) for k in range(12)])
        x, force, _ = SP.press(self.buffer.module)
        yaw = np.radians(SP.yaw_left(np.degrees(placed[:, 2])))
        self.stack = [(nominal[k] + x[k], placed[k, 1], yaw[k], placed[k, 3]) for k in range(12)]
        out = lambda ex, ey, a: int(np.sum((np.hypot(ex, ey) > POS_TOL) | (np.abs(np.degrees(a)) > YAW_TOL)))  # noqa: E731
        r = dict(force_N=float(force), x_before_mm=(placed[:, 0] - nominal).tolist(), x_after_mm=x.tolist(),
                 yaw_before_deg=np.degrees(placed[:, 2]).tolist(), yaw_after_deg=np.degrees(yaw).tolist(),
                 out_before=out(placed[:, 0] - nominal, placed[:, 1], placed[:, 2]), out_after=out(x, placed[:, 1], yaw))
        arrival = self.buffer.worst_x()[1]
        r.update(order=[int(p) + 1 for p in self.buffer.order], worst_x_mm=float(np.abs(x).max()), worst_x_arrival_mm=arrival)
        self.get_logger().info(f'{self.module}: pressed to length at S1b ({force:.0f} N); cells out of tolerance '
                               f'{r["out_before"]} as placed, {r["out_after"]} squeezed; worst along the line {np.abs(x).max():.2f} mm '
                               f'(the same cells as they arrived: {arrival:.2f})')
        return r

    def move(self, p, yaw, planner):
        good, dur, err, bad = self.mv.go(p, yaw, planner)
        if not good and planner == 'PTP':
            good, dur, err, bad = self.mv.go(p, yaw, 'RRTConnectkConfigDefault', pipeline='ompl')
        return good, dur

    def yaw_for(self, p, preferred, up):
        seed = self.mv.joints()
        for yaw in (preferred, preferred - math.pi):
            if self.mv.solve((p[0], p[1], p[2] + up), [yaw], seed)[0] is not None and \
                    self.mv.solve(p, [yaw], seed)[0] is not None:
                return yaw
        return preferred

    def execute(self, goal_handle):
        with self.lock:
            return self._execute(goal_handle)

    def _execute(self, goal_handle):
        g = goal_handle.request
        fb = CorrectionCmd.Feedback()
        end_plates_s = 0.0
        if g.module_id != self.module:
            end_plates_s += self.new_module(g.module_id)
        k = int(g.cell_index) - 1
        size = P.LC.PARTS['cell']
        up = P.LC.ASSUMED['approach']
        above = lambda p: (p[0], p[1], p[2] + up)  # noqa: E731
        # 1-2. arrival, height, locating
        fb.phase = fb.PICKING
        goal_handle.publish_feedback(fb)
        dz = self.rng.uniform(-self.dz_spread, self.dz_spread)
        dz_meas = dz + self.rng.normal(0, self.laser_sd)
        true_in = (SC.INFEED[0] + self.rng.uniform(-INFEED_SPREAD, INFEED_SPREAD),
                   SC.INFEED[1] + self.rng.uniform(-INFEED_SPREAD, INFEED_SPREAD),
                   self.rng.uniform(-INFEED_YAW, INFEED_YAW))
        roi = SC.roi_for(self.cam_in, *SC.INFEED, half=(35, 100))
        img, off = render(self.cam_in, SC.infeed_scene(*true_in, dz=dz), roi=roi, rng=self.rng)
        loc = Lo.parallax_correct(Lo.locate(img, off, self.H_in, SC.CELL[:2], near_xy=np.array(SC.INFEED),
                                            gsd=self.cam_in.gsd(self.Z)), self.cam_in, SC.CELL_TOP, dz_meas)
        located = (loc['x'], loc['y'], loc['yaw'])
        mz = P.LC.ASSUMED['magazine']['cell'][2]
        pick = (self.x0 + located[0] / 1e3, located[1] / 1e3, self.top + mz)
        self.mv.apply(world=[P.placed_box('infeed_cell', size, pick)])
        # 3. pick, then place at nominal + u
        nominal = (self.x0 * 1e3 + SC.nominal_x(k), 0.0, 0.0)
        # the place pose's wrist branch from nominal (a correction is sub-mm and under a degree: it
        # never changes the branch); the command itself is fixed only as the arm starts toward it
        flip = self.yaw_for((nominal[0] / 1e3, nominal[1] / 1e3, self.top + 0.095), math.pi, up) - math.pi
        pick_yaw = self.yaw_for(pick, math.pi + located[2], up)
        moves, ok, wait = 0.0, True, 0.0
        name = f'cell_{k + 1}'
        legs = [('PTP', lambda: above(pick), pick_yaw, None), ('LIN', lambda: pick, pick_yaw, 'attach'),
                ('LIN', lambda: above(pick), pick_yaw, None), ('PTP', lambda: above(place), None, 'placing'),
                ('LIN', lambda: place, None, 'detach'), ('LIN', lambda: above(place), None, None)]
        for planner, at, yaw, action in legs:
            if action == 'placing':
                fb.phase = fb.PLACING
                goal_handle.publish_feedback(fb)
                u_from, u_age = None, None
                if self.u_latest is None:
                    u = (g.dx * 1e3, g.dy * 1e3, g.dyaw)            # mm, mm, rad: until the first correction
                else:
                    (ux, uy, uyaw_deg), u_from, t_rx = self.u_latest   # the newest correction: commit
                    u, u_age = (ux, uy, math.radians(uyaw_deg)), self.now() - t_rx
                cmd = (nominal[0] + u[0], nominal[1] + u[1], u[2])
                place = (cmd[0] / 1e3, cmd[1] / 1e3, self.top + 0.095)
                place_yaw = math.pi + flip + cmd[2]
            good, dur = self.move(at(), yaw if yaw is not None else place_yaw, planner)
            ok &= good
            moves += dur
            self.away += dur
            if planner == 'PTP' and action is None:                  # above the pick point: is the next cell there yet?
                wait = max(0.0, self.swap_s - self.away) if k else 0.0
                moves += wait
            if yaw is not None and action is None and planner == 'LIN':    # up with the cell: the buffer may turn
                self.away, self.swap_s = 0.0, self.buffer.swap(k)[1]
            if action == 'attach':
                self.mv.apply(remove=['infeed_cell'])
                self.mv.apply(attach=self.mv.attached(name, size))
            if action == 'detach':
                self.mv.apply(detach=name)
                self.mv.apply(world=[P.placed_box(name, size, place)])
                self.placed.append(name)
        # 4. where it really lands
        g_across = math.cos(true_in[2]) * (true_in[0] - located[0]) + math.sin(true_in[2]) * (true_in[1] - located[1])
        grasp = (g_across, self.rng.normal(0, JAW_SD), self.rng.normal(0, JAW_YAW_SD))
        te = self.tcp_error
        landed = compose(compose((cmd[0] + te[0], cmd[1] + te[1], cmd[2] + te[2]), grasp),
                         (self.rng.normal(0, REPEAT_SD), self.rng.normal(0, REPEAT_SD), 0.0))
        dz_seat = dz + self.rng.normal(0, self.seat_sd)
        self.stack.append((landed[0] - self.x0 * 1e3, landed[1], landed[2], dz_seat))
        # 5. capture, then measure (on the worker when pipelined)
        fb.phase = fb.MEASURING
        goal_handle.publish_feedback(fb)
        roi = SC.roi_for(self.cam_st, SC.nominal_x(k), 0.0, half=(25, 85))
        img, off = render(self.cam_st, SC.stack_scene(list(self.stack)), roi=roi, rng=self.rng_cam)
        stamp = self.get_clock().now().to_msg()                     # capture: the image exists now
        truth = (landed[0] - nominal[0], landed[1] - nominal[1], landed[2])
        job = (self.module, k, img, off, stamp, dz_meas)
        if self.pipeline:
            self.jobs.put(job)
            e = (float('nan'),) * 3                                 # comes in the DefectReport
        else:
            e = self.measure(*job)
        press = None
        if k == 11:                                                 # the module's last cell: close it
            end_plates_s += self.place_end_plate('B')
            press = self.press_stack()
        res = CorrectionCmd.Result()
        res.placed = bool(ok)
        res.measured_error = [e[0] / 1e3, e[1] / 1e3, e[2]]
        res.message = json.dumps(dict(module=self.module, cell=k + 1, motion_s=moves, end_plates_s=end_plates_s, buffer_wait_s=wait, dz_mm=dz, dz_laser_mm=dz_meas,
                                      truth_mm_mm_rad=truth, located_infeed=located, infeed_true=true_in,
                                      u_applied_mm_mm_rad=u, u_from=u_from, u_age_s=u_age, pipelined=self.pipeline, press=press))
        goal_handle.succeed()
        return res

    def measure(self, module, k, img, off, stamp, dz_meas):
        """Locate cell k in the stack image and publish its DefectReport; e_k (mm, mm, rad)."""
        self.publish_image(img, off, stamp)
        try:
            m = Lo.locate(img, off, self.H_st, SC.CELL[:2], near_pose=(SC.nominal_x(k), 0.0, 0.0),
                          gsd=self.cam_st.gsd(self.Z))
            m = Lo.parallax_correct(m, self.cam_st, SC.CELL_TOP, dz_meas)
            e = (m['x'] - SC.nominal_x(k), m['y'], m['yaw'])          # mm, mm, rad
            seen = True
        except ValueError as ex:
            self.get_logger().warn(f'cell {k + 1}: stack camera could not measure it ({ex})')
            e, seen = (float('nan'),) * 3, False
        self.publish_report(module, k, e, seen, stamp)
        return e

    def publish_image(self, img, off, stamp):
        if self.image_mode == 'full':
            full = np.zeros((self.cam_st.height, self.cam_st.width), np.uint16)
            full[off[1]:off[1] + img.shape[0], off[0]:off[0] + img.shape[1]] = img
            img = full
        m = Image(height=int(img.shape[0]), width=int(img.shape[1]), encoding='mono16', is_bigendian=0,
                  step=int(img.shape[1] * 2), data=img.astype('<u2').tobytes())
        m.header.stamp, m.header.frame_id = stamp, 's1_cam_stack_optical'
        self.img_pub.publish(m)

    def publish_report(self, module, k, e, seen, stamp):
        r = DefectReport()
        r.header.stamp = stamp                                      # capture time (task 3.6)
        r.header.frame_id = 'pallet_datum'
        r.module_id, r.stage = module, DefectReport.S1_PLACEMENT
        out = seen and (math.hypot(e[0], e[1]) > POS_TOL or abs(math.degrees(e[2])) > YAW_TOL)
        r.result = DefectReport.INCOMPLETE if not seen else (DefectReport.NOK if out else DefectReport.OK)
        mm = Measurement(kind='cells', id=str(k + 1), capture='s1_stack', seen=bool(seen))
        if seen:
            mm.values = [KeyValue(key='dx', value=float(e[0]), unit='mm'), KeyValue(key='dy', value=float(e[1]), unit='mm'),
                         KeyValue(key='dyaw', value=float(math.degrees(e[2])), unit='deg')]
        r.measurements = [mm]
        self.pub.publish(r)


def main():
    rclpy.init()
    node = S1Station()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
