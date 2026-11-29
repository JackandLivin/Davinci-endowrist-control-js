#!/usr/bin/env python3
"""Drive the arm with sinusoids of known frequency, so latency can be measured
at each speed instead of at whatever speed a hand happened to move.

    Universal Manipulation Interface (Chi et al., RSS 2024), A3:
        we send a sequence of SINUSOIDAL position commands to the gripper, and
        then record a sequence of gripper width perceptions. The l_e2e can be
        obtained by computing the optimal alignment between the desired ... and
        the actual ... through cross-convolution.

This replaces the stylus for a measurement run: it publishes the same
`~/target_pose` and `~/roll_command` that touch_teleop_node does, so the
controller cannot tell the difference, and it refuses to start if the teleop is
still running (two publishers do not blend -- they alternate).

    # NOTE teleop:=false -- this node IS the teleop for the duration
    ros2 launch laparo_twist_controller laparo_dual.launch.py arms:=left teleop:=false

    ros2 run laparo_twist_controller latency_logger.py --arm left \
        --out ~/Rosota-Rollout/Rosota-FR3-Control/sim_validation/latency/sweep.npz
    ros2 run laparo_twist_controller latency_excite.py --arm left \
        --program ~/Rosota-Rollout/Rosota-FR3-Control/sim_validation/latency/sweep.json

    ros2 run laparo_twist_controller latency_analyze.py sweep.npz --program sweep.json

WHY A SWEEP AND NOT ONE MOTION
------------------------------
A cross-correlation returns one number, and for a pure delay that number is the
delay. This arm is not a pure delay: `position_gain` is a time constant and the
brake clamp adds another, and a first-order lag has phase arctan(w T) rather
than phase proportional to w. So "the best single time shift" depends on which
frequencies are in the command -- drive it slower and the SAME arm reports a
larger latency. One motion cannot tell you which of the two you are looking at.

A sweep can. Each segment is a single frequency, so the response has a
well-defined gain and phase, and

    latency(f) = -phase(f) / (2 pi f)

is exactly what a cross-correlation would have reported had it been driven at
that frequency alone. Fit the whole phase curve and the delay and the time
constant separate:

    phase(w) = -( w L + arctan(w T) )      gain(w) = 1 / sqrt(1 + (w T)^2)

`latency_analyze.py --program` does that fit. L is the part UMI's send-ahead
cancels exactly; T is a bandwidth limit that no amount of scheduling fixes.

AMPLITUDE IS NOT A FREE CHOICE
------------------------------
Three ceilings, and the tightest wins at every frequency:

  position   |p - p0| <= --amplitude on every axis, ALWAYS, as a hard clamp on
             the published target. p0 is the tip pose captured when this node
             starts, which is the pose the controller activated at unless
             something has moved the arm since.

  speed      peak |v| = A w <= --max-speed. This is the one that actually binds
             above ~0.2 Hz, and it is not conservatism: `max_linear_velocity` is
             0.05 m/s and the brake clamp `v^2/2a + v*lag` bites well below
             that. Past the clamp the plant is a rate limiter, and a phase
             measured through a rate limiter is not a phase.

             The default 0.025 m/s keeps the standing tracking error near
             v*lag = 5 mm, which is where the brake law is still close to
             linear (sqrt((a*lag)^2 + 2 a e) - a*lag is within a few percent of
             e/lag for e below about 5 mm, with a = 0.25 and lag = 0.2).

  tilt       the shaft pivots by atan(d / depth) for a lateral excursion d, so
             40 mm at 100 mm insertion is a 21.8 degree pivot against roughly
             35 degrees of usable range (HANDOFF section 19). --max-tilt-deg
             (10 by default) caps it, measured against the LIVE tip-to-trocar
             distance from ~/trocar_pose rather than a nominal depth. See
             tilt_limit() for why the governor makes this a validity limit and
             not only a safety one.

So A(f) = min(amplitude, max_speed / (2 pi f), depth * tan(max_tilt)). In
practice tilt binds at the bottom of the sweep and speed binds everywhere else,
and --amplitude is the outer guard rather than the operating point. That is the
arm telling you what it can do, not a limitation of the method.

SAFETY
------
  * refuses to start if anything else publishes to this arm's target topic
  * hard per-axis clamp about p0, on every published sample
  * every segment starts and ends through a raised-cosine envelope, so the
    command is continuous and its derivative is zero at both ends
  * aborts and holds if the measured tip leaves p0 by more than
    --abort-radius, or if tip_pose goes stale
  * Ctrl-C ramps the command back to p0 before exiting, and by default then
    asks the controller to return home, exactly as touch_teleop_node does
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import numpy as np

# ROS is imported lazily so that `Segment`, `tilt_limit` and `build_programme`
# can be imported by a process that has no ROS at all. The simulator's
# off-engine latency harness (Rosota-Simulator/isaac/latency_sweep_sim.py) does
# exactly that, which is what guarantees the sim is driven by the SAME
# programme as the rig rather than a second copy of the amplitude rules that
# can drift away from these.
try:
    import rclpy
    from geometry_msgs.msg import PoseStamped, Vector3Stamped
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import Bool, Float64
    from std_srvs.srv import Trigger
    HAVE_ROS = True
except ImportError:                       # pragma: no cover - exercised off-rig
    HAVE_ROS = False
    Node = object

AXES = {"x": 0, "y": 1, "z": 2}


def tool_frame(shaft: np.ndarray) -> np.ndarray:
    """Same construction as the controller's toolFrame() and the teleop's."""
    z = -shaft / np.linalg.norm(shaft)
    y = np.array([0.0, 0.0, 1.0]) - z * z[2]
    if np.linalg.norm(y) < 1e-6:
        y = np.array([0.0, 1.0, 0.0]) - z * z[1]
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])


def quat_from_matrix(m: np.ndarray):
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


def matrix_from_quat(x, y, z, w) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class Segment:
    """One constant-frequency stretch of the programme."""

    def __init__(self, kind, axis, freq, amp, cycles, settle):
        self.kind = kind              # "pose" | "roll"
        self.axis = axis              # 0/1/2 for pose, None for roll
        self.freq = freq
        self.amp = amp                # m, or rad for roll
        self.cycles = cycles
        self.settle = settle          # s of stillness before it starts
        self.duration = settle + cycles / freq
        self.t_start = None           # filled in as it runs
        self.t_end = None

    def value(self, t_in: float) -> float:
        """Displacement at `t_in` seconds into this segment, with a raised
        cosine over the first and last cycle so the command and its derivative
        are continuous at both joins."""
        t = t_in - self.settle
        if t <= 0.0:
            return 0.0
        period = 1.0 / self.freq
        total = self.cycles * period
        if t >= total:
            return 0.0
        # The envelope must not eat the whole segment: with few cycles, fade
        # over a fraction of it instead of a fixed cycle.
        fade = min(period, total * 0.25)
        env = 1.0
        if t < fade:
            env = 0.5 * (1.0 - math.cos(math.pi * t / fade))
        elif t > total - fade:
            env = 0.5 * (1.0 - math.cos(math.pi * (total - t) / fade))
        return self.amp * env * math.sin(2.0 * math.pi * self.freq * t)

    def as_dict(self):
        return dict(kind=self.kind, axis=self.axis, freq=self.freq, amp=self.amp,
                    cycles=self.cycles, settle=self.settle, duration=self.duration,
                    t_start=self.t_start, t_end=self.t_end)


def tilt_limit(args, depth: float) -> float:
    """The lateral excursion allowed by --max-tilt-deg at this insertion depth.

    THIS IS USUALLY THE BINDING LIMIT, and it is a geometry constraint rather
    than a comfort one. Under the RCM the shaft line runs through the trocar, so
    a lateral tip excursion `d` at insertion depth `L` pivots the whole
    instrument by `atan(d/L)`. At the nominal 100 mm depth a 40 mm excursion is
    a 21.8 degree pivot -- and LAPARO_CONTROL_HANDOFF.md section 19 puts the
    left arm's total usable pivot at about 35 degrees before joint 4 runs out of
    workspace.

    Two things go wrong long before the arm refuses. The joint-limit governor
    starts scaling the commanded twist as joints approach their stops, so the
    arm stops tracking the sine it was given -- and a gain and phase measured
    through a varying gain are not a gain and phase. And a large pivot sweeps
    the shaft through the trocar seal, which the tip-position command knows
    nothing about.

    10 degrees keeps the governor asleep and still leaves plenty of signal:
    at 90 mm depth it is a 15.9 mm amplitude, which is 3 orders of magnitude
    above the tip's noise floor.
    """
    if args.max_tilt_deg <= 0.0:
        return float("inf")
    return depth * math.tan(math.radians(args.max_tilt_deg))


def build_programme(args, depth: float | None = None) -> list[Segment]:
    """Frequencies x axes, with the amplitude each frequency can actually have.

    `depth` is the measured tip-to-trocar distance; None means "not known yet"
    and the preview uses --assumed-depth instead.
    """
    lateral = tilt_limit(args, args.assumed_depth if depth is None else depth)
    segments = []
    for axis_name in args.axes:
        for f in args.freqs:
            # three ceilings: position, speed, and shaft tilt. Tightest wins.
            amp = min(args.amplitude, args.max_speed / (2.0 * math.pi * f), lateral)
            cycles = int(max(args.min_cycles,
                             min(args.max_cycles, round(args.dwell * f))))
            segments.append(Segment("pose", AXES[axis_name], f, amp, cycles, args.settle))
    for f in args.jaw_freqs:
        # The jaw node ramps its own command at span/--travel-time, so a sine
        # faster than that ramp comes out a triangle. Cap the amplitude so the
        # peak rate stays inside it: A*w <= 1/travel_time.
        ramp_cap = (1.0 / (args.jaw_travel_time * 2.0 * math.pi * f)
                    if args.jaw_travel_time > 0.0 else float("inf"))
        amp = min(args.jaw_amplitude, ramp_cap)
        cycles = int(max(args.min_cycles, min(args.max_cycles, round(args.dwell * f))))
        segments.append(Segment("jaw", None, f, amp, cycles, args.jaw_settle))
    if args.roll_freqs:
        for f in args.roll_freqs:
            amp = min(math.radians(args.roll_amplitude_deg),
                      args.max_roll_speed / (2.0 * math.pi * f))
            cycles = int(max(args.min_cycles,
                             min(args.max_cycles, round(args.dwell * f))))
            segments.append(Segment("roll", None, f, amp, cycles, args.settle))
    return segments


class Excitation(Node):
    def __init__(self, args, segments):
        super().__init__("latency_excite")
        self.args = args
        self.segments = segments
        self.tip = None
        self.tip_rotation = None
        self.tip_stamp = 0.0
        self.p0 = None
        self.index = 0
        self.t_segment = None
        self.aborted = None
        self.finished = False
        self.stopping = False
        self.stop_from = None          # command at the moment Ctrl-C arrived
        self.stop_t0 = None
        self.roll_accum = 0.0
        self.started = time.time()
        self.p_cmd = None
        self.n_clamped = 0
        self.peak_excursion = 0.0

        self.homing_active = None
        self.create_subscription(
            Bool, args.homing_topic, self._on_homing,
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.return_home = self.create_client(Trigger, args.return_home_service)
        self.create_subscription(PoseStamped, args.tip_topic, self._on_tip,
                                 qos_profile_sensor_data)
        self.trocar = None
        self.depth = None
        self.create_subscription(PoseStamped, args.trocar_topic, self._on_trocar,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseStamped, args.target_topic,
                                         qos_profile_sensor_data)
        self.roll_pub = self.create_publisher(Vector3Stamped, args.roll_topic,
                                              qos_profile_sensor_data)
        # Only created when jaw segments were asked for: with no publisher the
        # jaw node never sees a command and the instrument is not touched at all.
        self.jaw_pub = (self.create_publisher(Float64, args.jaw_topic,
                                              qos_profile_sensor_data)
                        if any(s.kind == "jaw" for s in segments) else None)
        self.jaw_last = 0.0          # last fraction published, for the entry ramp
        self.create_timer(1.0 / args.rate, self._tick)

        total = sum(s.duration for s in segments) + args.lead_in
        self.get_logger().info(
            f"{args.arm.upper()} arm sweep: {len(segments)} segments, "
            f"{total:.0f} s total ({total / 60.0:.1f} min)\n"
            f"  driving {args.target_topic} at {args.rate:.0f} Hz\n"
            f"  hard clamp |p - p0| <= {args.amplitude * 1e3:.0f} mm on every axis, "
            f"abort beyond {args.abort_radius * 1e3:.0f} mm\n"
            f"  peak speed <= {args.max_speed * 1e3:.0f} mm/s")

    # -- inputs ------------------------------------------------------------
    def _on_tip(self, msg: PoseStamped):
        self.tip = np.array([msg.pose.position.x, msg.pose.position.y,
                             msg.pose.position.z])
        self.tip_rotation = matrix_from_quat(
            msg.pose.orientation.x, msg.pose.orientation.y,
            msg.pose.orientation.z, msg.pose.orientation.w)
        self.tip_stamp = time.time()
        if self.p0 is None and self.trocar is not None:
            self.p0 = self.tip.copy()
            self.p_cmd = self.tip.copy()
            self.get_logger().info(
                f"p0 (the controller's pose right now) = "
                f"{np.round(self.p0, 4).tolist()}; every command is referenced to it")
            self._rescale_for_depth()

    def _on_trocar(self, msg: PoseStamped):
        self.trocar = np.array([msg.pose.position.x, msg.pose.position.y,
                                msg.pose.position.z])

    def _rescale_for_depth(self):
        """Re-cap every amplitude against the MEASURED insertion depth.

        build_programme() ran before ROS was up and had to assume a depth. The
        tilt limit is the one that usually binds, so leaving the assumption in
        would mean commanding a pivot bigger or smaller than intended -- and
        bigger is the one that wakes the governor and invalidates the run.
        """
        self.depth = float(np.linalg.norm(self.p0 - self.trocar))
        lateral = tilt_limit(self.args, self.depth)
        changed = 0
        for seg in self.segments:
            if seg.kind != "pose":
                continue
            capped = min(seg.amp, lateral)
            if capped < seg.amp - 1e-9:
                seg.amp = capped
                changed += 1
        self.get_logger().info(
            f"measured insertion depth {self.depth * 1e3:.1f} mm "
            f"(assumed {self.args.assumed_depth * 1e3:.0f} mm)  ->  lateral limit "
            + ("none" if lateral == float("inf")
               else f"{lateral * 1e3:.1f} mm at {self.args.max_tilt_deg:.0f} deg tilt")
            + (f"; {changed} segment(s) reduced" if changed else "; nothing reduced"))
        if self.depth < 0.02:
            self.get_logger().error(
                f"insertion depth is only {self.depth * 1e3:.0f} mm. Is the instrument "
                f"actually in the trocar? Refusing to sweep.")
            self.aborted = "insertion depth too small"

    def _on_homing(self, msg: Bool):
        self.homing_active = bool(msg.data)

    def conflicting_publishers(self):
        return [(topic, count - 1)
                for topic in (self.args.target_topic, self.args.roll_topic)
                if (count := self.count_publishers(topic)) > 1]

    # -- the loop ----------------------------------------------------------
    def _tick(self):
        now = time.time()
        if self.p0 is None or self.finished:
            # p0 needs BOTH tip_pose and trocar_pose: the tilt cap cannot be
            # applied without the insertion depth, and starting without it would
            # sweep at whatever --assumed-depth happened to say.
            if not self.finished and now - self.started > 5.0:
                missing = [n for n, v in ((self.args.tip_topic, self.tip),
                                          (self.args.trocar_topic, self.trocar))
                           if v is None]
                if missing:
                    self.get_logger().warning(
                        f"still waiting for {', '.join(missing)} after "
                        f"{now - self.started:.0f} s -- is the controller active?",
                        throttle_duration_sec=5.0)
            return

        # watchdogs first: nothing below may run on a stale or runaway arm
        if now - self.tip_stamp > self.args.tip_timeout:
            return self._abort(f"{self.args.tip_topic} went stale "
                               f"({now - self.tip_stamp:.2f} s)")
        excursion = float(np.max(np.abs(self.tip - self.p0)))
        self.peak_excursion = max(self.peak_excursion, excursion)
        if excursion > self.args.abort_radius:
            return self._abort(f"the tip is {excursion * 1e3:.0f} mm from p0, past the "
                               f"{self.args.abort_radius * 1e3:.0f} mm abort radius")

        if self.aborted is not None:
            return self._publish(self.p0, 0.0, clutch=True)
        if self.stopping:
            return self._ramp_down(now)
        if now - self.started < self.args.lead_in:
            # Hold still and let the controller anchor its roll reference. The
            # clutch flag is LOW here on purpose: rollCorrection() re-anchors
            # whenever it is low, so this is the equivalent of not yet having
            # pressed the clutch.
            return self._publish(self.p0, 0.0, clutch=False)

        if self.t_segment is None:
            self.t_segment = now
            self.segments[self.index].t_start = now
            seg = self.segments[self.index]
            if seg.kind == "jaw":
                self.jaw_entry = self.jaw_last
            self.get_logger().info(
                f"[{self.index + 1}/{len(self.segments)}] {seg.kind} "
                + (f"axis {'xyz'[seg.axis]} " if seg.axis is not None else "")
                + f"{seg.freq:.3f} Hz  amp "
                + (f"{seg.amp * 1e3:.1f} mm" if seg.kind == "pose"
                   else f"{math.degrees(seg.amp):.1f} deg")
                + f"  {seg.cycles} cycles  {seg.duration:.1f} s"
                + (f"  (peak {seg.amp * 2 * math.pi * seg.freq * 1e3:.0f} mm/s)"
                   if seg.kind == "pose" else ""))

        seg = self.segments[self.index]
        t_in = now - self.t_segment
        if t_in >= seg.duration:
            seg.t_end = now
            self.index += 1
            self.t_segment = None
            if self.index >= len(self.segments):
                self.finished = True
                self.get_logger().info(
                    f"sweep complete in {now - self.started:.0f} s. "
                    f"peak tip excursion {self.peak_excursion * 1e3:.1f} mm, "
                    f"target clamped on {self.n_clamped} ticks. Ctrl-C to park.")
            return self._publish(self.p0, self.roll_accum, clutch=True)

        target = self.p0.copy()
        roll = self.roll_accum
        if seg.kind == "pose":
            target[seg.axis] += seg.value(t_in)
        elif seg.kind == "roll":
            roll = seg.value(t_in)
        else:
            self._publish_jaw(seg, t_in)
        self.roll_accum = roll
        self._publish(target, roll, clutch=True)

    def _publish_jaw(self, seg, t_in):
        """Sine about --jaw-center, with the settle window used to SLIDE there
        from wherever the jaws currently are.

        The envelope makes the sine start at zero amplitude, but the centre
        offset is still a step -- and a step on this channel is the jaws opening
        or closing on their own. So the settle is a raised-cosine ramp of the
        centre, not a pause.
        """
        if t_in < seg.settle:
            frac = 0.5 * (1.0 - math.cos(math.pi * t_in / max(seg.settle, 1e-3)))
            value = self.jaw_entry + (self.args.jaw_center - self.jaw_entry) * frac
        else:
            value = self.args.jaw_center + seg.value(t_in)
        value = min(1.0, max(0.0, value))
        self.jaw_last = value
        msg = Float64()
        msg.data = float(value)
        self.jaw_pub.publish(msg)

    def _ramp_down(self, now):
        """Ctrl-C: slide the command back to p0 over --stop-time, then stop."""
        if self.stop_from is None:
            self.stop_from = self.p_cmd.copy()
            self.stop_roll = self.roll_accum
            self.stop_t0 = now
        frac = min(1.0, (now - self.stop_t0) / max(self.args.stop_time, 1e-3))
        ease = 0.5 * (1.0 - math.cos(math.pi * frac))
        self._publish(self.stop_from + (self.p0 - self.stop_from) * ease,
                      self.stop_roll * (1.0 - ease), clutch=True)
        if frac >= 1.0:
            self.finished = True

    def _abort(self, why: str):
        if self.aborted is None:
            self.aborted = why
            self.get_logger().error(
                f"ABORT: {why}. Holding the command at p0; the controller's "
                f"command_timeout stops the arm if this node dies.")
        self._publish(self.p0, 0.0, clutch=True)

    def _publish(self, target: np.ndarray, roll: float, clutch: bool):
        # The clamp is applied to what actually goes on the wire, not to the
        # generator, so a bug anywhere above still cannot command more than
        # --amplitude from p0.
        bound = self.args.amplitude
        if self.depth is not None:
            bound = min(bound, tilt_limit(self.args, self.depth))
        clamped = np.clip(target, self.p0 - bound, self.p0 + bound)
        if not np.allclose(clamped, target):
            self.n_clamped += 1
        self.p_cmd = clamped

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.args.base_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = clamped
        # Informational, exactly as in touch_teleop_node: the controller takes
        # pitch/yaw from the RCM and roll from ~/roll_command.
        shaft = -self.tip_rotation[:, 2]
        x, y, z, w = quat_from_matrix(tool_frame(shaft))
        msg.pose.orientation.x = x
        msg.pose.orientation.y = y
        msg.pose.orientation.z = z
        msg.pose.orientation.w = w
        self.pub.publish(msg)

        out = Vector3Stamped()
        out.header.stamp = msg.header.stamp
        out.vector.x = float(roll)
        out.vector.y = 1.0 if clutch else 0.0
        self.roll_pub.publish(out)

    # -- output ------------------------------------------------------------
    def write_programme(self, path: Path):
        done = [s for s in self.segments if s.t_start is not None and s.t_end is not None]
        meta = dict(
            arm=self.args.arm,
            source="excite",
            p0=None if self.p0 is None else self.p0.tolist(),
            amplitude=self.args.amplitude,
            max_speed=self.args.max_speed,
            rate=self.args.rate,
            aborted=self.aborted,
            peak_excursion=self.peak_excursion,
            n_clamped=self.n_clamped,
            segments=[s.as_dict() for s in done],
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(meta, indent=2))
        self.get_logger().info(
            f"programme -> {path}  ({len(done)}/{len(self.segments)} segments completed)"
            + ("" if not self.aborted else f"   ABORTED: {self.aborted}"))
        if len(done) < len(self.segments):
            self.get_logger().warning(
                "the sweep did not finish. latency_analyze.py --program still works, "
                "it just has fewer frequencies to fit the phase curve through.")

    def park(self, timeout: float) -> bool:
        """Identical in shape to touch_teleop_node.park()."""
        if not self.return_home.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning(
                f"{self.args.return_home_service} is not there - leaving the arm "
                f"where it is.")
            return False
        future = self.return_home.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None or not future.result().success:
            reason = "no response" if future.result() is None else future.result().message
            self.get_logger().warning(f"return_home refused: {reason}")
            return False
        self.get_logger().info("returning to the start pose - hands off the arm")
        started = time.time()
        self.homing_active = None
        while time.time() - started < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.homing_active:
                break
        else:
            self.get_logger().warning("the controller never reported homing; exiting")
            return False
        while time.time() - started < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.homing_active is False:
                self.get_logger().info("back at the start pose")
                return True
        self.get_logger().warning("still homing; exiting. The controller stops by itself.")
        return False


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
    ap.add_argument("--arm", choices=("left", "right"), default="left")
    ap.add_argument("--controller", default="laparo_joint_velocity_controller")
    ap.add_argument("--program", type=Path, default=None,
                    help="where to write the segment list latency_analyze.py --program "
                         "reads; default sim_validation/latency/sweep_<arm>_<stamp>.json")
    ap.add_argument("--amplitude", type=float, default=0.04,
                    help="m: HARD per-axis limit on |target - p0|, clamped on every "
                         "published sample. Also the amplitude ceiling at the bottom "
                         "of the sweep, where speed is not the binding constraint")
    ap.add_argument("--max-speed", type=float, default=0.025,
                    help="m/s: peak commanded tip speed. Sets the amplitude at every "
                         "frequency above ~0.1 Hz. Raising it past ~0.03 pushes the "
                         "brake clamp into saturation and the phase stops meaning "
                         "anything (max_linear_velocity is 0.05)")
    ap.add_argument("--freqs", type=float, nargs="+",
                    default=[0.1, 0.15, 0.25, 0.4, 0.7, 1.1, 1.8, 3.0],
                    help="Hz, one segment each. Log-spaced by default so the phase "
                         "curve is sampled evenly in log w, which is what the (L, T) "
                         "fit needs. The band matters: with a time constant near "
                         "0.2 s, w*T runs from 0.13 to 3.8 across this sweep, so the "
                         "gain falls from ~1 to ~0.25 and the phase curve actually "
                         "bends -- which is what separates L from T. 0.1 Hz is the "
                         "only point where --amplitude binds instead of --max-speed, "
                         "and it anchors the low-frequency gain at 1")
    ap.add_argument("--axes", nargs="+", default=["x", "y", "z"], choices=list(AXES),
                    help="base-frame axes to sweep, in order")
    ap.add_argument("--roll-freqs", type=float, nargs="*", default=[0.25, 0.7, 1.8],
                    help="Hz for the shaft-roll channel; empty to skip it")
    ap.add_argument("--roll-amplitude-deg", type=float, default=25.0)
    ap.add_argument("--max-roll-speed", type=float, default=0.6,
                    help="rad/s peak; max_roll_velocity is 1.8 and the roll shares "
                         "max_total_angular_velocity with the pivot")
    ap.add_argument("--dwell", type=float, default=10.0,
                    help="s: target length of each segment, rounded to whole cycles")
    ap.add_argument("--min-cycles", type=int, default=3)
    ap.add_argument("--max-cycles", type=int, default=40)
    ap.add_argument("--settle", type=float, default=0.6,
                    help="s of stillness before each segment, so the previous one has "
                         "died away before the next is fitted")
    ap.add_argument("--lead-in", type=float, default=2.0,
                    help="s of stillness at the start, with the clutch flag LOW, so "
                         "the controller anchors its roll reference")
    ap.add_argument("--rate", type=float, default=200.0,
                    help="publish rate; matches touch_teleop_node so the controller "
                         "sees the same stream it always does")
    ap.add_argument("--jaw-freqs", type=float, nargs="*", default=[],
                    help="Hz for the JAW channel. EMPTY BY DEFAULT, which means this "
                         "node never publishes a jaw command and the instrument is not "
                         "touched. Needs jaw_touch_node started with "
                         "--allow-topic-command, and jaws:=true in the launch. UMI "
                         "measures gripper execution latency separately from the arm "
                         "(A3: 120 vs 100 ms), so this is a separate channel on purpose.\n"
                         "SWEEP IT FASTER THAN THE ARM. Measured 2026-08-16, the jaw is "
                         "about 25 ms and essentially a pure delay, so at 0.2-1.0 Hz its "
                         "gain never leaves 0.99 and the phase never leaves a few degrees "
                         "-- the fit then splits the total between L and T arbitrarily "
                         "(it reported 12.8 + 12.5 ms). A channel has to be driven where "
                         "its GAIN FALLS for L and T to separate, which for 25 ms means "
                         "single-digit Hz. Default suggestion: 0.5 1 2 4 6.")
    ap.add_argument("--jaw-topic", default=None,
                    help="default /<arm>/jaw_touch/jaw_command")
    ap.add_argument("--jaw-center", type=float, default=0.5,
                    help="open fraction the jaw sine swings about")
    ap.add_argument("--jaw-amplitude", type=float, default=0.35,
                    help="open fraction, peak. 0.5 +- 0.35 keeps the jaws off both hard "
                         "stops, and off the force floor where the grasp latch lives")
    ap.add_argument("--jaw-travel-time", type=float, default=0.4,
                    help="must MATCH jaw_touch_node's --travel-time. Used to cap the "
                         "jaw amplitude so the sine stays inside the node's own ramp "
                         "rate; past it the command is a triangle, not a sine")
    ap.add_argument("--jaw-settle", type=float, default=1.5,
                    help="s: the jaws SLIDE to --jaw-center over this window at the "
                         "start of each jaw segment, rather than stepping there")
    ap.add_argument("--max-tilt-deg", type=float, default=10.0,
                    help="deg: cap the shaft pivot. Under the RCM a lateral tip "
                         "excursion d at insertion depth L pivots the instrument by "
                         "atan(d/L), so 40 mm at 100 mm depth is 21.8 deg -- against "
                         "about 35 deg of usable pivot on the left arm (HANDOFF 19). "
                         "Long before that the joint-limit governor starts scaling the "
                         "commanded twist, and a phase measured through a varying gain "
                         "is not a phase. THIS IS USUALLY THE BINDING LIMIT. 0 disables "
                         "it and leaves only --amplitude and --max-speed")
    ap.add_argument("--assumed-depth", type=float, default=0.10,
                    help="m: insertion depth used for the --dry-run preview only. The "
                         "run itself measures it from ~/trocar_pose and re-caps every "
                         "amplitude before moving")
    ap.add_argument("--trocar-topic", default=None)
    ap.add_argument("--abort-radius", type=float, default=0.06,
                    help="m: stop driving if the MEASURED tip gets this far from p0")
    ap.add_argument("--tip-timeout", type=float, default=0.5)
    ap.add_argument("--stop-time", type=float, default=1.5,
                    help="s to slide the command back to p0 on Ctrl-C")
    ap.add_argument("--no-park", dest="park", action="store_false",
                    help="skip the return-to-home on exit")
    ap.add_argument("--park-timeout", type=float, default=40.0)
    ap.add_argument("--allow-shared-target", action="store_true",
                    help="publish even if something else already drives this arm. "
                         "Do not: the controller takes whichever message arrived last, "
                         "so a running touch_teleop_node and this node ALTERNATE, and "
                         "the sweep is then not a sweep")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the programme and the amplitude at each frequency, "
                         "then exit without touching ROS")
    ap.add_argument("--base-frame", default=None)
    ap.add_argument("--tip-topic", default=None)
    ap.add_argument("--target-topic", default=None)
    ap.add_argument("--roll-topic", default=None)
    ap.add_argument("--homing-topic", default=None)
    ap.add_argument("--return-home-service", default=None)
    args, _ = ap.parse_known_args()

    namespace = f"/{args.arm}"
    if args.base_frame is None:
        args.base_frame = f"{args.arm}_fr3_link0"
    for name, topic in (("tip_topic", "tip_pose"),
                        ("trocar_topic", "trocar_pose"),
                        ("target_topic", "target_pose"),
                        ("roll_topic", "roll_command"),
                        ("homing_topic", "homing_active"),
                        ("return_home_service", "return_home")):
        if getattr(args, name) is None:
            setattr(args, name, f"{namespace}/{args.controller}/{topic}")
    if args.jaw_topic is None:
        args.jaw_topic = f"/{args.arm}/jaw_touch/jaw_command"
    if not 0.0 <= args.jaw_center <= 1.0:
        ap.error("--jaw-center must be within 0..1")
    if args.jaw_freqs and args.jaw_center + args.jaw_amplitude > 1.0001:
        ap.error(f"--jaw-center {args.jaw_center} + --jaw-amplitude {args.jaw_amplitude} "
                 f"exceeds 1.0; the sine would sit on the open stop")
    if args.program is None:
        stamp = time.strftime("%Y%m%d_%H%M%S")
        args.program = _latency_dir() / f"sweep_{args.arm}_{stamp}.json"
    args.program = Path(args.program).expanduser()
    if args.amplitude <= 0 or args.max_speed <= 0:
        ap.error("--amplitude and --max-speed must be > 0")
    if args.abort_radius <= args.amplitude:
        ap.error(f"--abort-radius ({args.abort_radius}) must exceed --amplitude "
                 f"({args.amplitude}); the tip lags the command, so it needs room to "
                 f"be behind without tripping the watchdog")

    segments = build_programme(args)
    total = sum(s.duration for s in segments) + args.lead_in
    print(f"programme: {len(segments)} segments, {total:.0f} s ({total / 60.0:.1f} min)")
    lateral = tilt_limit(args, args.assumed_depth)
    print(f"caps: position {args.amplitude * 1e3:.0f} mm | speed "
          f"{args.max_speed * 1e3:.0f} mm/s | tilt {args.max_tilt_deg:.0f} deg = "
          + ("no limit" if lateral == float("inf") else f"{lateral * 1e3:.1f} mm")
          + f" at the ASSUMED {args.assumed_depth * 1e3:.0f} mm depth")
    print("      (the run re-measures the depth from ~/trocar_pose and re-caps "
          "before moving)")
    print(f"{'':>4} {'kind':<5} {'axis':<5} {'f [Hz]':>7} {'amp':>10} {'peak v':>10} "
          f"{'cycles':>7} {'s':>6}   binding")
    for i, s in enumerate(segments):
        if s.kind == "pose":
            peak = s.amp * 2 * math.pi * s.freq
            lateral = tilt_limit(args, args.assumed_depth)
            speed_cap = args.max_speed / (2 * math.pi * s.freq)
            bind = min((abs(s.amp - args.amplitude), "position"),
                       (abs(s.amp - speed_cap), "speed"),
                       (abs(s.amp - lateral), f"tilt ({args.max_tilt_deg:.0f} deg)"))[1]
            print(f"{i + 1:>4} {s.kind:<5} {'xyz'[s.axis]:<5} {s.freq:>7.3f} "
                  f"{s.amp * 1e3:>7.1f} mm {peak * 1e3:>7.1f} mm/s {s.cycles:>7} "
                  f"{s.duration:>6.1f}   {bind}")
        elif s.kind == "roll":
            peak = s.amp * 2 * math.pi * s.freq
            bind = "speed" if s.amp < math.radians(args.roll_amplitude_deg) - 1e-9 \
                else "amplitude"
            print(f"{i + 1:>4} {s.kind:<5} {'-':<5} {s.freq:>7.3f} "
                  f"{math.degrees(s.amp):>6.1f} deg {peak:>6.2f} rad/s {s.cycles:>7} "
                  f"{s.duration:>6.1f}   {bind}")
        else:
            peak = s.amp * 2 * math.pi * s.freq
            bind = "ramp rate" if s.amp < args.jaw_amplitude - 1e-9 else "amplitude"
            print(f"{i + 1:>4} {s.kind:<5} {'-':<5} {s.freq:>7.3f} "
                  f"{s.amp * 100:>6.1f} %  {peak * 100:>6.1f} %/s {s.cycles:>7} "
                  f"{s.duration:>6.1f}   {bind}")
    if args.dry_run:
        return

    rclpy.init(args=sys.argv)
    node = Excitation(args, segments)

    stopping = {"now": False}

    def on_sigint(_signum, _frame):
        if stopping["now"]:
            raise KeyboardInterrupt
        stopping["now"] = True

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    settle = time.time() + 1.5
    while rclpy.ok() and time.time() < settle and not stopping["now"]:
        rclpy.spin_once(node, timeout_sec=0.05)
    conflicts = [] if args.allow_shared_target else node.conflicting_publishers()
    if conflicts:
        detail = "\n".join(f"  {topic}: {n} other publisher(s)" for topic, n in conflicts)
        node.get_logger().fatal(
            f"something else is already driving this arm:\n{detail}\n"
            f"Refusing to start. Relaunch with teleop:=false, or stop the "
            f"touch_teleop_node:\n"
            f"  ros2 topic info {args.target_topic} --verbose")
        node.destroy_node()
        rclpy.shutdown()
        return

    try:
        while rclpy.ok() and not stopping["now"] and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.finished and rclpy.ok():
            node.get_logger().info("interrupted - sliding the command back to p0")
            node.stopping = True
            deadline = time.time() + args.stop_time + 1.0
            while rclpy.ok() and time.time() < deadline and not node.finished:
                rclpy.spin_once(node, timeout_sec=0.02)
        node.write_programme(args.program)
        if args.park and rclpy.ok() and node.aborted is None:
            node.park(args.park_timeout)
    except KeyboardInterrupt:
        node.get_logger().warning("interrupted twice - leaving the arm where it is")
        node.write_programme(args.program)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
