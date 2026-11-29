#!/usr/bin/env python3
"""Record every stream needed to measure this rig's latency, UMI style.

    Universal Manipulation Interface (Chi et al., RSS 2024), appendix A4:
        l_e2e = the optimal alignment between a sequence of DESIRED end-effector
        poses and the measured ACTUAL end-effector poses.  Due to safety
        concerns, we directly teleoperate the robot to generate the desired
        end-effector pose sequences.

That is exactly what this does.  It PUBLISHES NOTHING -- it is a pure observer,
so it can run alongside a live teleop session without becoming the second
publisher that `touch_teleop_node.conflicting_publishers` exists to refuse.
Drive the arm by hand as you normally would; this writes an .npz that
`latency_analyze.py` turns into numbers.

    # terminal 1..3 -- the usual bring-up (bridge, arms, teleop, jaws)
    ros2 launch laparo_twist_controller laparo_dual.launch.py arms:=left

    # terminal 4 -- this
    ros2 run laparo_twist_controller latency_logger.py --arm left \
        --out ~/Rosota-Rollout/Rosota-FR3-Control/sim_validation/latency/real_left.npz

    # then
    ros2 run laparo_twist_controller latency_analyze.py \
        ~/Rosota-Rollout/Rosota-FR3-Control/sim_validation/latency/real_left.npz

WHAT IT RECORDS, AND WHY EACH ONE
---------------------------------
| stream            | source                      | rate    | what it is for      |
|-------------------|-----------------------------|---------|---------------------|
| pen               | /dev/shm/<block>, mmap      | 1 kHz   | the true INPUT      |
| ~/target_pose     | topic                       | 200 Hz  | DESIRED tip (A4)    |
| ~/tip_pose        | topic                       | 200 Hz  | ACTUAL tip (A4)     |
| ~/roll_command    | topic                       | 200 Hz  | roll input + clutch |
| /<ns>/joint_states| topic                       | ~1 kHz  | the joints          |
| ~/jaw_angle       | topic (jaw_touch_node)       | 50 Hz   | jaw COMMAND         |
| ~/jaw_measured    | topic (jaw_touch_node)       | 15 Hz   | jaw ACTUAL          |
| ~/posture         | topic                       | 200 Hz  | governor / envelope |

The pen is read straight out of shared memory rather than off a topic on
purpose: the topic does not exist, and if it did it would carry the teleop
node's own scheduling delay -- which is one of the things being measured.  The
bridge stamps every sample with `gettimeofday`, so `stamp_us * 1e-6` is on the
SAME epoch as `time.time()` and as ROS system time.  The poll loop therefore
de-duplicates on that stamp and stores the bridge's clock, not its own: poll
jitter cannot leak into the measurement.

TWO CLOCKS PER MESSAGE, DELIBERATELY
------------------------------------
Every topic sample stores both `header.stamp` (when the publisher says it
happened) and the receive time (when this process saw it).  UMI splits latency
the same way and needs both:

    l_obs    = t_recv - t_publisher          (A2: observation latency)
    l_e2e    = align(desired, actual)        (A4: end to end)
    l_action = l_e2e - l_obs                 (A3: what to send early by)

Aligning on header stamps measures the CONTROLLER; aligning on receive times
measures what a policy sitting where this node sits would actually see.  Both
are written out and the analyser reports both.

HOW TO DRIVE IT (this decides whether the numbers mean anything)
---------------------------------------------------------------
Cross-correlation needs the input to actually contain the frequencies you want
to resolve.  Creeping smoothly around gives a broad, ambiguous peak.

  1. Hold the clutch.  Push the pen back and forth along ONE axis, ~2-3 cm at
     the tip, roughly one cycle a second, for ~20 s.  Repeat for the other two.
  2. ~20 s of loose 3D scribbling at the same amplitude and speed.
  3. ~20 s of pen TWIST back and forth (this is the roll channel; it has its
     own latency and UMI compensates arm and gripper separately for exactly
     this reason).
  4. ~10 open/close cycles on the white button, ~1 s apart, for the jaws.

Keep the amplitude modest.  `max_linear_velocity` is 0.05 m/s and the brake
clamp (`v^2/2a + v*lag`) bites below that; once the command saturates, the
plant is no longer linear and a cross-correlation lag stops being a latency.
The analyser reports the saturated fraction and warns above 10 %.

Segments with the clutch RELEASED are useless and must not be included: the
teleop node sets `p_cmd = tip_position` there, so desired and actual are
identical by construction and correlate at exactly zero lag.  The clutch flag
rides in `roll_command.vector.y`, so the analyser can cut those out -- which is
why the roll topic is recorded even when only translation is of interest.
"""
from __future__ import annotations

import argparse
import json
import mmap
import signal
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

# --- touch_bridge shared-memory block (Rosota-Simulator/touch_bridge.c) -----
# Same layout as touch_teleop_node.py; kept as its own copy because this file
# has to be runnable when nothing else is (that is the point of a logger).
SHM_MAGIC = 0x54424147
OFF_MAGIC, OFF_SEQ, OFF_BUTTONS = 0, 8, 12
OFF_POS, OFF_TF, OFF_GIMBAL, OFF_STAMP = 16, 40, 168, 192
SHM_SIZE = 240

ARM_SHM = {"left": "touch_bridge", "right": "touch_bridge_right"}


def quat_from_matrix(m: np.ndarray):
    """(x, y, z, w) from a rotation matrix.  Same branchy form as the teleop's,
    so a pose logged here and a pose published there agree bit for bit."""
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = 0.5 / np.sqrt(trace + 1.0)
        return ((m[2, 1] - m[1, 2]) * s, (m[0, 2] - m[2, 0]) * s,
                (m[1, 0] - m[0, 1]) * s, 0.25 / s)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(max(1e-12, 1.0 + m[i, i] - m[j, j] - m[k, k]))
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    return (q[0], q[1], q[2], (m[k, j] - m[j, k]) / s)


class PenReader:
    """Seqlock-consistent READ-ONLY view of one touch_bridge block.

    Opened 'rb' / ACCESS_READ rather than the teleop's 'r+b': a logger has no
    business being able to write into the block the arm is being flown from.
    """

    def __init__(self, name: str):
        path = "/dev/shm/" + name.lstrip("/").removeprefix("dev/shm/")
        try:
            self._file = open(path, "rb")
        except FileNotFoundError:
            raise SystemExit(
                f"{path}: nothing here. Start the bridge first:\n"
                f'  ~/Rosota-Simulator/touch_bridge --device "Left Device" --shm {name}')
        self.mm = mmap.mmap(self._file.fileno(), SHM_SIZE, access=mmap.ACCESS_READ)
        if struct.unpack_from("<I", self.mm, OFF_MAGIC)[0] != SHM_MAGIC:
            raise SystemExit(f"{path}: wrong magic - not a touch_bridge block")
        stamp = struct.unpack_from("<Q", self.mm, OFF_STAMP)[0]
        age = time.time() - stamp * 1e-6
        if stamp == 0 or age > 1.0:
            raise SystemExit(
                f"{path} exists but nothing is publishing into it "
                f"({'never written' if stamp == 0 else f'{age:.1f} s stale'})"
                f" - the touch_bridge for this arm is not running.")

    def read(self):
        """(stamp_s, position_m[3], R[3x3], buttons, gimbal[3]) or None."""
        for _ in range(64):
            s0 = struct.unpack_from("<I", self.mm, OFF_SEQ)[0]
            if s0 & 1:
                continue
            pos = struct.unpack_from("<3d", self.mm, OFF_POS)
            tf = struct.unpack_from("<16d", self.mm, OFF_TF)
            gim = struct.unpack_from("<3d", self.mm, OFF_GIMBAL)
            btn = struct.unpack_from("<I", self.mm, OFF_BUTTONS)[0]
            stamp = struct.unpack_from("<Q", self.mm, OFF_STAMP)[0]
            if struct.unpack_from("<I", self.mm, OFF_SEQ)[0] == s0:
                break
        else:
            return None
        # column-major OpenGL layout: tf[0:3]/[4:7]/[8:11] = x/y/z axes
        rotation = np.array([[tf[0], tf[4], tf[8]],
                             [tf[1], tf[5], tf[9]],
                             [tf[2], tf[6], tf[10]]])
        return (stamp * 1e-6, np.array(pos) * 1e-3, rotation, int(btn), np.array(gim))


class Channel:
    """An append-only column store.  Lists, not a growing ndarray: appends are
    O(1) and this runs inside 1 kHz callbacks."""

    def __init__(self, *names):
        self.names = names
        self.rows: list[tuple] = []

    def add(self, *row):
        self.rows.append(row)

    def arrays(self, prefix: str) -> dict:
        if not self.rows:
            return {f"{prefix}_{n}": np.zeros((0,)) for n in self.names}
        out = {}
        cols = list(zip(*self.rows))
        for name, col in zip(self.names, cols):
            out[f"{prefix}_{name}"] = np.asarray(col, dtype=np.float64)
        return out

    def __len__(self):
        return len(self.rows)


class LatencyLogger(Node):
    def __init__(self, args):
        super().__init__("latency_logger")
        self.args = args
        # A swept-sine run (latency_excite.py) has no stylus at all, so the pen
        # is optional. It is still the DEFAULT, because for a hand-driven
        # session it is the only record of the true input.
        self.pen = None
        if args.pen:
            try:
                self.pen = PenReader(args.shm)
            except SystemExit as exc:
                if not args.pen_required:
                    self.get_logger().warning(
                        f"no stylus: {exc}\nCarrying on without the pen channel. "
                        f"target->tip (the UMI A4 number) does not need it; "
                        f"pen->target and pen->tip will be missing.")
                else:
                    raise

        self.ch = {
            # the bridge's own stamp is authoritative; t_poll is kept only so a
            # reader can see how badly this process was scheduled
            "pen": Channel("t", "t_poll", "px", "py", "pz",
                           "qx", "qy", "qz", "qw", "buttons",
                           "g0", "g1", "g2"),
            "target": Channel("t_hdr", "t_recv", "px", "py", "pz",
                              "qx", "qy", "qz", "qw"),
            "tip": Channel("t_hdr", "t_recv", "px", "py", "pz",
                           "qx", "qy", "qz", "qw"),
            "roll": Channel("t_hdr", "t_recv", "twist", "clutch"),
            "joints": Channel("t_hdr", "t_recv", *[f"q{i}" for i in range(7)],
                              *[f"dq{i}" for i in range(7)]),
            "jaw_cmd": Channel("t_recv", "deg"),
            "jaw_meas": Channel("t_servo", "t_recv", "deg", "load", "current"),
            "posture": Channel("t_hdr", "t_recv", *[f"d{i}" for i in range(14)]),
        }
        self.joint_order: list[str] = []

        self.create_subscription(PoseStamped, args.target_topic,
                                 self._on_target, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, args.tip_topic,
                                 self._on_tip, qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, args.roll_topic,
                                 self._on_roll, qos_profile_sensor_data)
        self.create_subscription(JointState, args.joint_topic,
                                 self._on_joints, qos_profile_sensor_data)
        self.create_subscription(Float64, args.jaw_topic,
                                 self._on_jaw_cmd, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, args.jaw_measured_topic,
                                 self._on_jaw_meas, qos_profile_sensor_data)
        if args.posture_topic:
            self.create_subscription(Float64MultiArray, args.posture_topic,
                                     self._on_posture, qos_profile_sensor_data)

        self.t0 = time.time()
        self.stop = threading.Event()
        self.pen_thread = None
        if self.pen is not None:
            self.pen_thread = threading.Thread(target=self._pen_loop, daemon=True)
            self.pen_thread.start()
        self.create_timer(args.status_period, self._status)

        self.get_logger().info(
            f"logging {(args.arm or 'single').upper()} arm -> {args.out}\n"
            + (f"  pen      /dev/shm/{args.shm}  (poll {args.pen_rate:.0f} Hz, "
               f"de-duplicated on the bridge's own stamp)\n"
               if self.pen is not None else "  pen      not recorded\n") +
            f"  desired  {args.target_topic}\n"
            f"  actual   {args.tip_topic}\n"
            f"  roll     {args.roll_topic}\n"
            f"  joints   {args.joint_topic}\n"
            f"  jaws     {args.jaw_topic} / {args.jaw_measured_topic}\n"
            f"Drive the arm by hand. Ctrl-C writes the file.")

    # -- pen ---------------------------------------------------------------
    def _pen_loop(self):
        """Poll shared memory on its own thread, paced against a monotonic
        deadline so a slow callback elsewhere cannot stretch the interval."""
        period = 1.0 / self.args.pen_rate
        nxt = time.perf_counter()
        last_stamp = -1.0
        while not self.stop.is_set():
            nxt += period
            sample = self.pen.read()
            if sample is not None:
                stamp, pos, rot, buttons, gim = sample
                # The bridge writes at 1 kHz; polling faster than that re-reads
                # the same sample. Storing it twice would put a staircase into
                # a signal that is meant to be a smooth position.
                if stamp != last_stamp:
                    last_stamp = stamp
                    qx, qy, qz, qw = quat_from_matrix(rot)
                    self.ch["pen"].add(stamp, time.time(), *pos, qx, qy, qz, qw,
                                       float(buttons), *gim)
            slack = nxt - time.perf_counter()
            if slack > 0:
                time.sleep(slack)
            else:                       # fell behind: resynchronise, do not spin
                nxt = time.perf_counter()

    # -- topics ------------------------------------------------------------
    @staticmethod
    def _stamp(header) -> float:
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def _pose_row(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        return (self._stamp(msg.header), time.time(),
                p.x, p.y, p.z, o.x, o.y, o.z, o.w)

    def _on_target(self, msg: PoseStamped):
        self.ch["target"].add(*self._pose_row(msg))

    def _on_tip(self, msg: PoseStamped):
        self.ch["tip"].add(*self._pose_row(msg))

    def _on_roll(self, msg: Vector3Stamped):
        self.ch["roll"].add(self._stamp(msg.header), time.time(),
                            msg.vector.x, msg.vector.y)

    def _on_joints(self, msg: JointState):
        if not self.joint_order:
            self.joint_order = list(msg.name)
        q = list(msg.position[:7]) + [0.0] * max(0, 7 - len(msg.position))
        dq = list(msg.velocity[:7]) + [0.0] * max(0, 7 - len(msg.velocity))
        self.ch["joints"].add(self._stamp(msg.header), time.time(), *q[:7], *dq[:7])

    def _on_jaw_cmd(self, msg: Float64):
        self.ch["jaw_cmd"].add(time.time(), msg.data)

    def _on_jaw_meas(self, msg: Float64MultiArray):
        # [t_servo, position_deg, load_percent, current_ma] -- see jaw_touch_node
        d = list(msg.data) + [0.0] * max(0, 4 - len(msg.data))
        self.ch["jaw_meas"].add(d[0], time.time(), d[1], d[2], d[3])

    def _on_posture(self, msg: Float64MultiArray):
        d = list(msg.data) + [0.0] * max(0, 14 - len(msg.data))
        self.ch["posture"].add(0.0, time.time(), *d[:14])

    # -- status ------------------------------------------------------------
    def _status(self):
        elapsed = time.time() - self.t0
        counts = {k: len(v) for k, v in self.ch.items()}
        held = 0.0
        rows = self.ch["roll"].rows
        if len(rows) > 1:
            t = np.array([r[0] for r in rows])
            c = np.array([r[3] for r in rows])
            held = float(np.sum(np.diff(t) * (c[:-1] > 0.5)))
        missing = [k for k, n in counts.items() if n == 0]
        self.get_logger().info(
            f"{elapsed:6.1f} s   " +
            "  ".join(f"{k} {n / max(elapsed, 1e-6):5.0f}Hz" for k, n in counts.items())
            + f"   clutch-held {held:5.1f} s"
            + (f"   NOTHING ON: {', '.join(missing)}" if missing else ""))

    # -- output ------------------------------------------------------------
    def write(self, path: Path):
        self.stop.set()
        if self.pen_thread is not None:
            self.pen_thread.join(timeout=1.0)
        out = {}
        for name, channel in self.ch.items():
            out.update(channel.arrays(name))
        meta = dict(
            arm=self.args.arm or "single",
            shm=self.args.shm,
            controller=self.args.controller,
            target_topic=self.args.target_topic,
            tip_topic=self.args.tip_topic,
            roll_topic=self.args.roll_topic,
            joint_topic=self.args.joint_topic,
            joint_order=self.joint_order,
            scale=self.args.scale,
            map_reference=self.args.map_reference,
            map_roll_offset=self.args.map_roll_offset,
            note=self.args.note,
            t0=self.t0,
            duration=time.time() - self.t0,
            counts={k: len(v) for k, v in self.ch.items()},
            source="real",
        )
        out["meta_json"] = np.array(json.dumps(meta))
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, **out)

        held = 0.0
        if len(self.ch["roll"]) > 1:
            t = np.array([r[0] for r in self.ch["roll"].rows])
            c = np.array([r[3] for r in self.ch["roll"].rows])
            held = float(np.sum(np.diff(t) * (c[:-1] > 0.5)))
        self.get_logger().info(
            f"wrote {path}  ({path.stat().st_size / 1e6:.1f} MB, "
            f"{meta['duration']:.1f} s, {held:.1f} s with the clutch held)")
        if held < 10.0:
            self.get_logger().warning(
                f"only {held:.1f} s of clutch-held motion. Everything outside the "
                f"clutch has target == tip BY CONSTRUCTION (touch_teleop_node sets "
                f"p_cmd = tip_position when released), so it correlates at zero lag "
                f"and tells you nothing. Aim for 60 s or more.")


def _latency_dir() -> Path:
    """`sim_validation/latency` inside THIS checkout, not inside $HOME's.

    ⚠ THIS DEFAULT USED TO BE `Path.home() / "Rosota-FR3-Control/..."`, WHICH
    MEANT A LATENCY RUN STARTED FROM THE ROLLOUT COPY WROTE ITS .npz INTO
    ANOTHER PERSON'S WORKING TREE. A stale read is recoverable; a write into
    someone else's uncommitted work is not, and the operator would have had no
    reason to look there for the file they had just recorded.

    Resolved from `__file__` so each checkout keeps its own measurements.
    `--out` / `--program` still override.
    """
    for parent in Path(__file__).resolve().parents:
        cand = parent / "sim_validation" / "latency"
        if cand.is_dir():
            return cand
    return Path.home() / "Rosota-FR3-Control/sim_validation/latency"


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=tuple(ARM_SHM), default="left",
                    help="picks the stylus block, the namespace and the TF prefix "
                         "together, exactly as touch_teleop_node.py does")
    ap.add_argument("--controller", default="laparo_joint_velocity_controller",
                    help="controller node name the topics hang off. Pass "
                         "'laparo_twist_controller' for the Cartesian rollback path")
    ap.add_argument("--out", type=Path, default=None,
                    help="output .npz; default sim_validation/latency/real_<arm>_<stamp>.npz")
    ap.add_argument("--pen-rate", type=float, default=1000.0,
                    help="shared-memory poll rate, Hz. The bridge writes at 1 kHz and "
                         "samples are de-duplicated on ITS stamp, so raising this buys "
                         "nothing but CPU")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop and write after this many seconds (0 = until Ctrl-C)")
    ap.add_argument("--status-period", type=float, default=2.0)
    ap.add_argument("--no-pen", dest="pen", action="store_false",
                    help="do not record the stylus. A swept-sine run "
                         "(latency_excite.py) has no stylus, and target->tip -- the "
                         "number UMI A4 defines -- does not involve it")
    ap.add_argument("--pen-required", action="store_true",
                    help="fail instead of warning when the touch_bridge block is "
                         "missing. Use for a hand-driven session, where a silently "
                         "absent pen means the run measured nothing it was meant to")
    ap.add_argument("--note", default="", help="free text stored in the file's metadata")
    # recorded into the metadata so the analyser can report what the session was
    # configured as; this node never uses them to compute anything
    ap.add_argument("--scale", type=float, default=1.0 / 3.0,
                    help="the teleop's --scale, for the record")
    ap.add_argument("--map-reference", default="tool", help="the teleop's --map-reference")
    ap.add_argument("--map-roll-offset", type=float, default=0.0,
                    help="the teleop's --map-roll-offset")
    ap.add_argument("--shm", default=None)
    ap.add_argument("--target-topic", default=None)
    ap.add_argument("--tip-topic", default=None)
    ap.add_argument("--roll-topic", default=None)
    ap.add_argument("--joint-topic", default=None)
    ap.add_argument("--jaw-topic", default=None)
    ap.add_argument("--jaw-measured-topic", default=None)
    ap.add_argument("--posture-topic", default=None)
    ap.add_argument("--no-posture", dest="want_posture", action="store_false")
    args, _ = ap.parse_known_args()

    namespace = f"/{args.arm}"
    if args.shm is None:
        args.shm = ARM_SHM[args.arm]
    for name, topic in (("target_topic", "target_pose"),
                        ("tip_topic", "tip_pose"),
                        ("roll_topic", "roll_command"),
                        ("posture_topic", "posture")):
        if getattr(args, name) is None:
            setattr(args, name, f"{namespace}/{args.controller}/{topic}")
    if args.joint_topic is None:
        args.joint_topic = f"{namespace}/joint_states"
    if args.jaw_topic is None:
        args.jaw_topic = f"{namespace}/jaw_touch/jaw_angle"
    if args.jaw_measured_topic is None:
        args.jaw_measured_topic = f"{namespace}/jaw_touch/jaw_measured"
    if not args.want_posture:
        args.posture_topic = None
    if args.out is None:
        stamp = time.strftime("%Y%m%d_%H%M%S")
        args.out = _latency_dir() / f"real_{args.arm}_{stamp}.npz"
    args.out = Path(args.out).expanduser()

    rclpy.init(args=sys.argv)
    node = LatencyLogger(args)

    # Same shape as touch_teleop_node's: rclpy's default handler tears the
    # context down, and the file still has to be written after the spin stops.
    # A second Ctrl-C gets out immediately.
    stopping = {"now": False}

    def on_sigint(_signum, _frame):
        if stopping["now"]:
            raise KeyboardInterrupt
        stopping["now"] = True

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    deadline = node.t0 + args.duration if args.duration > 0.0 else float("inf")
    try:
        while rclpy.ok() and not stopping["now"] and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.write(args.out)
    except KeyboardInterrupt:
        node.get_logger().warning("interrupted twice - not writing the file")
    finally:
        node.stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
