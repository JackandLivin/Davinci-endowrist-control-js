#!/usr/bin/env python3
"""White (back) stylus button -> instrument jaws open. One node per arm.

Mirrors the simulator's gripper binding (Rosota-Simulator/isaac/teleop_left_touch.py:
"hold the WHITE (back) stylus button and the jaws open to their full angle
(rate-limited); release and they close back"), driving the real STS3215 servo in
the instrument handle instead of a simulated joint.

    ros2 run laparo_twist_controller jaw_touch_node.py --arm left
    ros2 run laparo_twist_controller jaw_touch_node.py --arm right --dry-run

laparo_dual.launch.py starts one per arm. It reads the SAME shared-memory block
as that arm's touch_teleop_node, but in its own process: this one talks to a
1 Mbps serial bus with blocking reads, and that has no business sharing a loop
with the thing steering a robot arm.

Why it re-uses Actuated_Laparo/servo_control instead of reimplementing
---------------------------------------------------------------------
That package already owns the parts that are easy to get dangerously wrong: the
per-instrument travel calibration, the board-identity registry, a stall detector
that can tell a jam from hard acceleration (load and current alone cannot -- a
free move peaks HIGHER than the mechanical stop), and an over-temperature guard
that waits for a sustained reading instead of one spiking sample. Re-deriving any
of that here would mean two copies of a safety behaviour, drifting apart.

The travel this node commands comes from servo_calib_<tool>.json itself, so a
re-measure in the GUI lands on the jaws at the next start with no second number
to keep in step. devices.json still says which end is 'open'.

The two instruments' travels do not overlap -- gripper 266.4-301.1 deg, cutter
216.3-252.2 deg -- which is what makes a swapped board detectable rather than
merely unlucky. Applying the gripper's range to the cutter would drive it ~50 deg
into its hard stop.

What a fault does here, and why
-------------------------------
A stall LIMITS TRAVEL; it does not cut torque. Torque-off drops whatever the jaws
are holding and needs a release-and-press to undo, which during a rollout ends
the episode for a servo that is mechanically fine. So the jam angle is recorded,
that direction is refused, the other stays free, and the grip survives. Only a
sustained over-temperature still cuts torque -- there the servo itself is what is
at risk, and holding position is what keeps heating it.

How far the button opens, and how the jaws get there
----------------------------------------------------
--button-open is the opening the held button asks for (1 = the whole travel, the
default; laparo_dual.launch.py passes each arm its own, jaw_button_open_left 0.542 and
jaw_button_open_right 0.408 since 2026-11-27, or jaw_button_open for both). --button-ease
is the time a press or a release takes: with it the command leaves where it was
and arrives where it is going along half a cosine, without a jump in speed at
either end, instead of the constant-rate ramp of --travel-time (0 = that ramp,
the default; the launch file passes jaw_button_ease). Only the button's own
presses and releases are shaped; an opening that arrives on ~/jaw_command is
followed as before.
"""
from __future__ import annotations

import argparse
import math
import mmap
import os
import struct
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Float64MultiArray

# --- touch_bridge shared-memory block (Rosota-Simulator/touch_bridge.c) -----
# Only the button word is needed here; the pose fields are the teleop's business.
SHM_MAGIC = 0x54424147
OFF_MAGIC, OFF_SEQ, OFF_BUTTONS, OFF_STAMP = 0, 8, 12, 192
SHM_SIZE = 240

BUTTON_MASKS = {"front": 0x1, "back": 0x2, "any": 0x3}
ARM_SHM = {"left": "touch_bridge", "right": "touch_bridge_right"}

def _default_servo_control() -> Path:
    """The `Actuated_Laparo/servo_control` belonging to THIS checkout.

    ⚠ THIS USED TO BE `Path.home() / "Rosota-FR3-Control/..."`, AND THAT WAS A
    BUG WITH TEETH. There are two checkouts of this repo on the rig -- one that
    another person works in, and the copy under ~/Rosota-Rollout that the
    rollout stack runs from. With the home path baked in, a jaw node launched
    out of the Rollout copy still read the OTHER checkout's `devices.json`, so
    the open/close angles the jaws actually used were whatever that person's
    tree happened to hold. `devices.json` is gitignored, so nothing recorded
    which one had been read, and the jaws simply behaved differently on
    different days.

    Resolving from `__file__` instead makes each checkout drive its own
    hardware definition. The walk-up covers both places this file runs from:

        <repo>/ros2_ws/src/laparo_twist_controller/scripts/     (source)
        <repo>/ros2_ws/install/laparo_twist_controller/lib/...  (installed)

    `$LAPARO_SERVO_CONTROL` and `--servo-control` still override, and the old
    home path stays as the last resort so a checkout laid out some other way
    keeps working.
    """
    for parent in Path(__file__).resolve().parents:
        cand = parent / "Actuated_Laparo" / "servo_control"
        if (cand / "servo_driver.py").exists():
            return cand
    return Path.home() / "Rosota-FR3-Control/Actuated_Laparo/servo_control"


DEFAULT_SERVO_CONTROL = _default_servo_control()


def load_servo_control(path: Path):
    """Import servo_driver + devices from the Actuated_Laparo tree.

    Not a ROS package and not on PYTHONPATH, so it is imported by path. Failing
    here is reported with the path that was tried, because the usual cause is a
    checkout laid out differently from the one this file sits in.
    """
    path = path.expanduser().resolve()
    if not (path / "servo_driver.py").exists():
        raise SystemExit(
            f"{path}/servo_driver.py not found. Point --servo-control (or "
            f"$LAPARO_SERVO_CONTROL) at Actuated_Laparo/servo_control.")
    sys.path.insert(0, str(path))
    import devices          # noqa: E402
    import servo_driver     # noqa: E402
    return servo_driver, devices


def ease_step(u: float, start: float, goal: float, lead: float = 0.0) -> float:
    """Where a move from `start` to `goal` is at the fraction `u` of its time.

    Half a cosine, (1 - cos(pi u)) / 2 of the way: the command leaves `start`
    and arrives at `goal` with no speed. `lead` is the speed the command had
    when the move began, times the move's duration; it is carried on and run
    down to nothing (the Hermite term u (1 - u)^2), so that a button let go in
    the middle of an opening turns the jaws round without a jolt. With the
    command at rest (`lead` 0) the move is the half cosine alone.
    """
    u = min(1.0, max(0.0, u))
    return (start + (goal - start) * 0.5 * (1.0 - math.cos(math.pi * u))
            + lead * u * (1.0 - u) ** 2)


class ButtonClient:
    """Seqlock-consistent reader for one touch_bridge block's button word."""

    def __init__(self, name: str):
        self._last = 0
        shm_path = "/dev/shm/" + name.lstrip("/").removeprefix("dev/shm/")
        try:
            self._file = open(shm_path, "r+b")
        except FileNotFoundError:
            raise SystemExit(
                f"{shm_path}: nothing here. Start the bridge first:\n"
                f'  ~/Rosota-Simulator/touch_bridge --device "..." --shm {name}')
        self.mm = mmap.mmap(self._file.fileno(), SHM_SIZE)
        if struct.unpack_from("<I", self.mm, OFF_MAGIC)[0] != SHM_MAGIC:
            raise SystemExit(f"{shm_path}: wrong magic - not a touch_bridge block")
        stamp = struct.unpack_from("<Q", self.mm, OFF_STAMP)[0]
        age = time.time() - stamp * 1e-6
        if stamp == 0 or age > 1.0:
            raise SystemExit(
                f"{shm_path} exists but nothing is publishing into it "
                f"({'never written' if stamp == 0 else f'{age:.1f} s stale'})"
                f" - the touch_bridge for this arm is not running.")

    def buttons(self) -> int:
        """The button word, or the last one if the block could not be read.

        Returning 0 on a failed read -- which is what this did -- is not a
        neutral default: 0 means "the white button is UP", so a torn read makes
        the jaws start closing on their own. Holding the previous value turns
        the same event into one skipped tick, and the travel ramp makes that
        invisible.
        """
        for _ in range(64):
            s0 = struct.unpack_from("<I", self.mm, OFF_SEQ)[0]
            if s0 & 1:
                continue
            btn = struct.unpack_from("<I", self.mm, OFF_BUTTONS)[0]
            if struct.unpack_from("<I", self.mm, OFF_SEQ)[0] == s0:
                self._last = int(btn)
                return self._last
        return self._last


class JawTouch(Node):
    def __init__(self, args):
        super().__init__("jaw_touch")
        self.args = args
        self.mask = BUTTON_MASKS[args.button]
        # The stylus is the normal input, but a swept-sine latency run has no
        # Touch at all. Refusing to start there would make the jaw channel
        # unmeasurable without a hand on the pen, which is the opposite of what
        # --allow-topic-command is for. Without a bridge AND without the topic,
        # this node has no input and should still refuse.
        try:
            self.touch = ButtonClient(args.shm)
        except SystemExit as exc:
            if not args.allow_topic_command:
                raise
            self.touch = None
            self.get_logger().warning(
                f"no stylus ({str(exc).splitlines()[0]}); running on ~/jaw_command "
                f"alone. The white-button override is NOT available in this mode.")

        self.servo_driver, self.devices = load_servo_control(args.servo_control)
        registry = self.devices.DeviceRegistry.load(create=False)
        self.arm = registry.arm(args.arm)
        # ⚠ SAY WHICH CHECKOUT THE JAW DEFINITION CAME FROM. `devices.json` is
        # gitignored, there are two checkouts on this rig, and the open/close
        # angles live only in that file -- so "which one was read" is not
        # recoverable after the fact unless it is printed here.
        self.get_logger().info(
            f"servo_control: {Path(args.servo_control).expanduser().resolve()}")
        self.open_deg, self.close_deg = self._travel_endpoints()
        self.span = abs(self.close_deg - self.open_deg)
        if self.span < 1.0:
            raise SystemExit(
                f"{self.arm.label}: open ({self.open_deg:.1f} deg) and close "
                f"({self.close_deg:.1f} deg) are {self.span:.2f} deg apart, which is "
                f"not a usable travel. Re-measure with servo_control's "
                f"'가동 범위 측정', or check devices.json.")

        self.servo = None
        self.stall = self.servo_driver.StallDetector()
        # Duration-based, like the stall guard: the temperature byte returns the
        # odd wild sample, and cutting torque on one of those drops the jaws
        # mid-rollout for a servo that is running at 40 C.
        self.overheat = self.servo_driver.OverheatDetector()
        self.pressed = False
        self.armed = False          # becomes True on the first press -- see _tick
        # Closed is the safe assumption until something better is known.
        # _connect() immediately overwrites this with the measured position, so
        # on real hardware it is only ever the --dry-run value -- and leaving it
        # at 0.0 there published an "open fraction" of 9.3, since 0 deg is far
        # outside the 269-301 deg travel this instrument actually has.
        self.command_deg = self.close_deg
        self.cut_out = False        # overheat latch; cleared by a release
        # Learned travel stops. A stall no longer cuts torque -- it records the
        # angle the jaws could not get past and refuses to command beyond it in
        # that direction, so the grip is kept and the rollout carries on. One per
        # direction: jamming while opening must not forfeit the closing stop that
        # was learned earlier, or vice versa.
        self.limit_lo = None        # lowest angle the jaws may be sent to
        self.limit_hi = None        # highest angle the jaws may be sent to
        # Which way the command is travelling (+1 / -1 / 0 = parked). Taken from
        # the command ramp, not from command-minus-position: once a limit bites,
        # the servo can sit a hair PAST the command and flip that difference's
        # sign, which is exactly when the direction has to be right.
        self.command_dir = 0.0
        # A press or a release of the button, while --button-ease is set: the
        # command then moves along half a cosine instead of the plain ramp.
        # (when it began, the command then, the command's speed then in deg/s);
        # None while no such move is running.
        self.ease = None
        self.command_rate = 0.0     # deg/s, the command's speed over the last tick
        self._feedback_countdown = 0

        if not args.dry_run:
            self._connect()

        self.angle_pub = self.create_publisher(Float64, "~/jaw_angle",
                                               qos_profile_sensor_data)
        self.open_pub = self.create_publisher(Float64, "~/jaw_open",
                                              qos_profile_sensor_data)
        # `jaw_angle` is the COMMAND. Publishing only that makes the jaws look
        # like they have no dynamics at all, and UMI measures the gripper's
        # execution latency separately from the arm's for exactly the reason
        # this hides (RSS 2024, A3: arm 100 ms, gripper 120 ms -- compensating
        # both with one number is what breaks the release timing on a toss).
        # The feedback poll already reads the servo's real position; this makes
        # it observable. [t_servo, position_deg, load_percent, current_ma].
        self.measured_pub = self.create_publisher(Float64MultiArray, "~/jaw_measured",
                                                  qos_profile_sensor_data)
        self.measured = None

        # Optional topic input, for latency_excite.py's swept-sine jaw segments.
        # OFF unless asked for: this is a serial servo that closes on tissue, and
        # a topic is reachable by anything on the graph while the white button is
        # not.
        #
        # Two rules make it safe to have at all:
        #   * the BUTTON AND THE TOPIC ARE OR'd, on the OPEN side. Whichever asks
        #     for more opening wins, so the physical button can always release
        #     the jaws and can never be overridden into closing them.
        #   * a stale topic HOLDS the current command rather than falling back to
        #     the button. Falling back would mean closing, and a publisher dying
        #     mid-grasp must not become a closing motion.
        self.topic_fraction = None
        self.topic_stamp = 0.0
        if args.allow_topic_command:
            self.create_subscription(Float64, "~/jaw_command", self._on_jaw_command,
                                     qos_profile_sensor_data)
            self.get_logger().warning(
                f"{self.arm.label}: ~/jaw_command is LIVE (--allow-topic-command). "
                f"The white button still wins on the opening side, and a command "
                f"older than {args.command_timeout:.1f} s holds instead of closing.")
        self.create_timer(1.0 / args.rate, self._tick)
        self.get_logger().info(
            f"{self.arm.label}: {args.button} (white) button on /dev/shm/{args.shm} "
            f"-> open {self.open_deg:.1f} deg / close {self.close_deg:.1f} deg "
            f"({self.span:.1f} deg in {args.travel_time:.2f} s)"
            + ("  [DRY RUN - no servo]" if args.dry_run else ""))
        button_deg = self.close_deg + args.button_open * (self.open_deg - self.close_deg)
        self.get_logger().info(
            f"{self.arm.label}: the held button opens to {args.button_open * 100:.0f} % "
            f"of the travel ({button_deg:.1f} deg); a press and a release take "
            + (f"{args.button_ease:.2f} s along half a cosine"
               if args.button_ease > 0.0 else "the ramp above"))
        lo, hi = args.jaw_range
        if (lo, hi) != (0.0, 1.0):
            self.get_logger().info(
                f"{self.arm.label}: commanding {lo * 100:.0f}-{hi * 100:.0f} % of "
                f"travel ({lo * self.span:.1f} deg short of the closed stop, "
                f"{(1.0 - hi) * self.span:.1f} deg short of the open stop), so the "
                f"servo never parks on one. --jaw-range 0,1 for the full travel.")
        if args.jaw_margin > 0.0:
            self.get_logger().info(
                f"{self.arm.label}: --jaw-margin {args.jaw_margin:.1f} deg held off "
                f"each measured extreme.")

    def _travel_endpoints(self) -> tuple[float, float]:
        """(open, close) in degrees, taken from the travel calibration itself.

        The jaws run on the MEASURED extremes, inset by --jaw-margin (0 by
        default), rather than on devices.json's open_deg/close_deg. Those are a
        hand-editable window meant for shaping the leader-handle mapping, and a
        number typed there silently costs the jaws travel that the last sweep
        actually proved is there. Reading servo_calib_<tool>.json here means a
        re-measure lands on the jaws the next time this node starts, with no
        second value to keep in step.

        devices.json still decides the DIRECTION: open_deg > close_deg is the
        legitimate 'closing raises the angle' wiring, and which end of the
        travel is 'open' is not something the calibration can know.
        """
        cfg_open, cfg_close = self.arm.output_range()
        calib = self.arm.load_calibration()
        if calib is None:
            self.get_logger().warning(
                f"{self.arm.label}: no {self.arm.servo_calib} -- falling back to "
                f"devices.json ({cfg_open:.1f} -> {cfg_close:.1f} deg). Run "
                f"servo_control's '가동 범위 측정' to drive the jaws on measured travel.")
            return cfg_open, cfg_close

        margin = self.args.jaw_margin
        low = calib.measured_min_deg + margin
        high = calib.measured_max_deg - margin
        open_deg, close_deg = ((low, high) if cfg_open <= cfg_close
                               else (high, low))
        self.get_logger().info(
            f"{self.arm.label}: travel from {self.arm.servo_calib} -- measured "
            f"{calib.measured_min_deg:.1f}-{calib.measured_max_deg:.1f} deg, "
            f"margin {margin:.1f} deg -> open {open_deg:.1f} / close {close_deg:.1f} deg "
            f"(devices.json said {cfg_open:.1f} -> {cfg_close:.1f})")
        return open_deg, close_deg

    # -- servo ---------------------------------------------------------------
    def _connect(self) -> None:
        """Open the bound board, and only that board."""
        binding = self.arm.servo
        if not binding.bound:
            raise SystemExit(
                f"{self.arm.label}: no servo board registered. Bind it once:\n"
                f"  cd {self.args.servo_control} && python devices.py probe\n"
                f"  python devices.py bind {self.arm.key} --servo-serial <SN>")
        port = binding.resolve()
        if port is None:
            # Deliberately NOT falling back to whatever else is plugged in. The
            # other board is the other instrument, and its travel is 35 deg away.
            raise SystemExit(
                f"{self.arm.label}: the registered board (SN {binding.serial_number}, "
                f"last seen on {binding.port}) is not connected. Check its USB and "
                f"power. Refusing to adopt a different board -- that is how the "
                f"cutter ends up with the gripper's travel limits.")

        self.servo = self.servo_driver.STS3215(
            port=port, servo_id=self.arm.servo_id, baudrate=self.arm.baudrate,
            calib_path=self.arm.servo_calib_path)
        model = self.servo.connect()

        # STS3215 applies the calibration file's own margin_deg (5 deg for the
        # GUI's benefit), and write_pos_ex() clamps to it -- so without this the
        # driver would quietly throw away the travel _travel_endpoints() just
        # granted. Re-apply the same record at --jaw-margin so the node's
        # endpoints are reachable. The file is not rewritten: the GUI keeps its
        # own margin, and this stays a jaw-side decision.
        calib = self.arm.load_calibration()
        if calib is not None and calib.margin_deg != self.args.jaw_margin:
            self.servo.apply_calibration(self.servo_driver.ServoCalibration(
                calib.measured_min_deg, calib.measured_max_deg,
                self.args.jaw_margin, calib.samples))
            self.get_logger().info(
                f"{self.arm.label}: software limits relaxed to "
                f"{self.servo.min_angle_deg:.1f}-{self.servo.max_angle_deg:.1f} deg "
                f"for the jaws (file keeps margin {calib.margin_deg:.1f} deg)")

        position = self.servo.read_angle()
        if not self.arm.travel_matches(position) and not self.args.force:
            self.servo.close()
            raise SystemExit(
                f"{self.arm.label}: the servo on {port} reads {position:.1f} deg, which is "
                f"outside this instrument's measured travel "
                f"({self.arm.load_calibration().measured_min_deg:.1f}-"
                f"{self.arm.load_calibration().measured_max_deg:.1f} deg). The boards are "
                f"probably swapped -- 'python devices.py probe' will say which is which. "
                f"--force overrides, but read that number first.")

        # Adopt where the jaws ACTUALLY are, then hold. Commanding open or close
        # at startup would slam them somewhere the operator did not ask for, and
        # they may well be around tissue.
        self.command_deg = position
        self.servo.set_torque(True)
        self.servo.move_to_angle(position, speed=self.arm.speed, acc=self.arm.acc)
        self.get_logger().info(
            f"servo model {model} on {port} at {position:.1f} deg; holding here until the "
            f"first {self.args.button} press.")

    def _release(self) -> None:
        if self.servo is not None:
            try:
                self.servo.close(release_torque=True)
            except Exception as exc:                      # noqa: BLE001
                self.get_logger().warning(f"servo close: {exc}")
            self.servo = None

    # -- loop ----------------------------------------------------------------
    def _tick(self) -> None:
        pressed = bool(self.touch.buttons() & self.mask) if self.touch else False
        edge = pressed != self.pressed

        if pressed and not self.pressed:
            if not self.armed:
                self.armed = True
                self.get_logger().info("armed: jaws now follow the white button")
            # Every press is a retry: the operator has seen the instrument and is
            # asking for the travel back. Cheap now that a stall only limits
            # travel -- a stop that is still there is re-learned in one stall
            # window, with torque never leaving. Topic-driven rollouts send no
            # press, so there the limits stand until the node restarts.
            self._clear_limits("re-armed by press")
            if self.cut_out:
                # A release-then-press is the acknowledgement. Re-arming on the
                # release alone would let a jammed jaw resume the moment the
                # operator let go, which is the opposite of what they meant.
                self.cut_out = False
                self.stall.reset()
                self.overheat.reset()
                if self.servo is not None:
                    try:
                        self.command_deg = self.servo.read_angle()
                        self.servo.set_torque(True)
                    except self.servo_driver.ServoError as exc:
                        self.get_logger().error(f"could not re-enable torque: {exc}")
                        self.cut_out = True
                self.get_logger().info("torque restored after cut-out")
        self.pressed = pressed
        if edge and self.args.button_ease > 0.0:
            # From where the command is and with the speed it has, so that a
            # press in the middle of a move bends it instead of restarting it.
            self.ease = (time.monotonic(), self.command_deg, self.command_rate)

        if self.armed and not self.cut_out:
            fraction = self.args.button_open if pressed else 0.0
            if self.topic_fraction is not None:
                if time.time() - self.topic_stamp <= self.args.command_timeout:
                    fraction = max(fraction, self.topic_fraction)
                elif not pressed:
                    # stale and no button: hold, do not close
                    fraction = None
            if fraction is None:
                target = self.command_deg
            else:
                # The full measured travel, both ends.
                #
                # 2026-08-23 this defaulted to 0,0.8: the endpoints then came from
                # devices.json and a commanded 1.0 drove the servo into its OPEN
                # stop and held it there -- load climbs, nothing moves, and
                # StallDetector cuts torque, costing a release-and-press. Only the
                # opening direction ever jammed; full closure is fine, because the
                # jaws meet tissue, or meet the closed stop with the travel ramp
                # already at its slowest.
                #
                # 2026-09-02, by decision: the jaws run on the measured travel
                # directly (see _travel_endpoints), so the cap is off and the last
                # sweep's own extremes are what the servo is asked for. If the open
                # end starts tripping the stall guard again, that is the same jam
                # as before -- raise --jaw-margin (2 deg is enough to clear a stop
                # a hand sweep pushed into) rather than re-inserting a fraction cap,
                # so the number stays in the same units as the calibration.
                lo, hi = self.args.jaw_range
                fraction = min(hi, max(lo, fraction))
                target = self.close_deg + fraction * (self.open_deg - self.close_deg)
            target = self._apply_block(target)
            if self.ease is not None:
                # The button was pressed or let go less than --button-ease ago:
                # go to wherever the target now is along half a cosine from where
                # the command was then. The target is taken afresh every tick --
                # the console lowers the opening it holds a moment AFTER the first
                # press of a take-over, and that must bend this move, not end it.
                began, start, rate = self.ease
                u = (time.monotonic() - began) / self.args.button_ease
                if u >= 1.0:
                    self.ease = None
                else:
                    low, high = sorted((self.open_deg, self.close_deg))
                    target = self._apply_block(min(high, max(low, ease_step(
                        u, start, target, rate * self.args.button_ease))))
            step = (self.span / self.args.travel_time / self.args.rate
                    if self.args.travel_time > 0.0 else self.span)
            delta = target - self.command_deg
            if abs(delta) > 1e-9:
                self.command_dir = 1.0 if delta > 0.0 else -1.0
            moved = max(-step, min(step, delta))
            self.command_deg += moved
            self.command_rate = moved * self.args.rate
            if self.servo is not None:
                try:
                    self.servo.move_to_angle(self.command_deg, speed=self.arm.speed,
                                             acc=self.arm.acc)
                except self.servo_driver.ServoError as exc:
                    self.get_logger().error(f"servo write failed: {exc}")
        else:
            # not armed yet, or torque cut: nothing is commanded, no move runs
            self.ease = None
            self.command_rate = 0.0

        self._poll_feedback()
        self._publish()

    def _on_jaw_command(self, msg: Float64) -> None:
        """Open fraction, 0 = closed .. 1 = fully open. Clamped, never trusted."""
        value = float(msg.data)
        if not (value == value):                      # NaN
            return
        self.topic_fraction = min(1.0, max(0.0, value))
        self.topic_stamp = time.time()
        if not self.armed:
            # Arming is what the FIRST white-button press does, and it exists so
            # the jaws never move before an operator has asked for anything. A
            # topic publisher is an operator asking, so it arms too -- but say so.
            self.armed = True
            self.get_logger().info("armed by ~/jaw_command: jaws now follow the topic")

    def _poll_feedback(self) -> None:
        """Stall and temperature watch, at its own slower rate.

        Every tick would spend most of the bus on a reply nobody reads; the
        stall detector needs a 0.25 s window, so ~15 Hz is ample.
        """
        if self.servo is None:
            return
        self._feedback_countdown -= 1
        if self._feedback_countdown > 0:
            return
        self._feedback_countdown = max(1, int(round(self.args.rate / self.args.feedback_rate)))

        try:
            state = self.servo.read_feedback()
        except self.servo_driver.ServoError as exc:
            self.get_logger().warning(f"feedback read failed: {exc}", throttle_duration_sec=2.0)
            return

        # Stamped with the servo read's OWN time, not the publish time: this
        # poll runs at feedback_rate while _publish runs at rate, so using the
        # publish time would add up to a whole command tick of made-up jitter
        # to a signal whose entire purpose is measuring tens of milliseconds.
        self.measured = (state.timestamp, state.position_deg,
                         state.load_percent, state.current_ma)

        if self.cut_out:
            return

        if self.stall.update(state):
            self._block_travel(state)

        # Overheat is the one thing still worth cutting torque for: the servo is
        # the thing at risk, and holding position is what keeps heating it. It
        # takes a sustained reading (OverheatDetector), so a spiking temperature
        # byte no longer ends an episode.
        if self.args.temperature_cutout and self.overheat.update(state):
            self.cut_out = True
            try:
                self.servo.set_torque(False)
            except self.servo_driver.ServoError as exc:
                self.get_logger().error(f"could not cut torque: {exc}")
            self.get_logger().error(
                f"{self.arm.label}: torque cut -- overheated "
                f"({state.temperature_c} C for "
                f"{self.overheat.elapsed(state.timestamp):.1f} s). Release the white "
                f"button and press again to restore. This arm only; the other "
                f"instrument is untouched.")

    def _block_travel(self, state) -> None:
        """Stop driving into whatever the jaws just hit, without letting go.

        Cutting torque here used to cost a release-and-press, and it dropped
        whatever the jaws were holding -- during a rollout that ends the episode
        for a servo that is mechanically fine. So a stall installs a travel limit
        instead: back off --jaw-backoff degrees so the load comes off, refuse
        further travel that way, and leave torque ON and the grip intact. The
        other direction is untouched, so the jaws can always let go.

        A limit is never tightened once set: re-reports of the same jam arrive
        every stall window, and letting each one move the limit would ratchet the
        jaws shut. It is dropped only on a fresh press (_clear_limits) -- the
        operator asking for the travel back. A topic-driven rollout sends no
        press, so there the limit holds until the node restarts, which is what
        keeps a policy from grinding on the same stop for an entire episode.
        """
        self.stall.reset()
        direction = self.command_dir
        backoff = self.args.jaw_backoff

        if direction < 0.0:                       # driving toward lower angles
            if self.limit_lo is not None:
                return                            # same jam, already limited
            self.limit_lo = state.position_deg + backoff
            limit, way = self.limit_lo, self._way_name(-1.0)
        elif direction > 0.0:                     # driving toward higher angles
            if self.limit_hi is not None:
                return
            self.limit_hi = state.position_deg - backoff
            limit, way = self.limit_hi, self._way_name(1.0)
        else:
            # Loaded while parked -- a grip bearing down on tissue. Cap the
            # CLOSING direction only, and do not back off: there is no stop to
            # unload, and retreating would slacken the grip. Opening stays free,
            # because releasing is the one thing the jaws must always be able to
            # do, obstruction or not.
            closing_up = self.close_deg > self.open_deg
            if (self.limit_hi if closing_up else self.limit_lo) is not None:
                return
            if closing_up:
                self.limit_hi = state.position_deg
            else:
                self.limit_lo = state.position_deg
            limit = state.position_deg
            way = "no further closing, opening still free"

        self.command_deg = self._apply_block(self.command_deg)
        self.get_logger().warning(
            f"{self.arm.label}: jaws stopped at {state.position_deg:.1f} deg "
            f"(load {state.load_percent:.0f} %, {state.current_ma:.0f} mA). "
            f"Travel limited to {limit:.1f} deg ({way}) -- torque kept, grip kept. "
            f"Clears on the next release-and-press.")

    def _clear_limits(self, why: str) -> None:
        """Forget the learned stops. The operator has had a look by now."""
        if self.limit_lo is None and self.limit_hi is None:
            return
        self.limit_lo = self.limit_hi = None
        self.command_dir = 0.0
        self.get_logger().info(f"{self.arm.label}: travel limits cleared ({why})")

    def _way_name(self, direction: float) -> str:
        """'no further opening' / 'closing', for whichever way *direction* is."""
        opening = direction * (self.open_deg - self.close_deg) > 0.0
        return f"no further {'opening' if opening else 'closing'}"

    def _apply_block(self, target: float) -> float:
        """Clamp a target inside whatever travel the jaws have proved they have."""
        if self.limit_lo is not None:
            target = max(target, self.limit_lo)
        if self.limit_hi is not None:
            target = min(target, self.limit_hi)
        return target

    def _publish(self) -> None:
        angle = Float64()
        angle.data = float(self.command_deg)
        self.angle_pub.publish(angle)
        fraction = Float64()
        # 1 = fully open, 0 = fully closed, whichever way round the degrees run.
        fraction.data = float(
            (self.command_deg - self.close_deg) / (self.open_deg - self.close_deg))
        self.open_pub.publish(fraction)
        if self.measured is not None:
            measured = Float64MultiArray()
            measured.data = [float(v) for v in self.measured]
            self.measured_pub.publish(measured)
            # One publish per read. Re-publishing a held sample at the command
            # rate would make a 15 Hz signal look like 50 Hz and put a staircase
            # into the cross-correlation.
            self.measured = None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=("left", "right"), default="left",
                    help="which arm of devices.json: left = gripper, right = cutter")
    ap.add_argument("--shm", default=None,
                    help="touch_bridge block; default follows --arm")
    ap.add_argument("--button", choices=tuple(BUTTON_MASKS), default="back",
                    help="stylus button that OPENS the jaws while held. back = the "
                         "white one; front is the teleop clutch (default: back)")
    ap.add_argument("--servo-control", type=Path,
                    default=Path(os.environ.get("LAPARO_SERVO_CONTROL",
                                                DEFAULT_SERVO_CONTROL)),
                    help="path to Actuated_Laparo/servo_control")
    ap.add_argument("--travel-time", type=float, default=0.4,
                    help="seconds for a full open or close. Expressed as a TIME, not "
                         "deg/s, so both instruments feel the same despite their "
                         "different spans (34.7 vs 35.9 deg measured). 0 = step, "
                         "letting the servo's own speed/acc settings do the limiting")
    ap.add_argument("--button-open", type=float, default=1.0, metavar="FRACTION",
                    help="how far the held button opens the jaws, as a fraction of "
                         "the travel: 1 (default) = fully, 0.5 = half way. The "
                         "opening on ~/jaw_command is not limited by it")
    ap.add_argument("--button-ease", type=float, default=0.0, metavar="SECONDS",
                    help="time a press or a release of the button takes. The command "
                         "then goes from where it is to where the button puts it "
                         "along half a cosine: no jump in speed when it sets off or "
                         "when it arrives. 0 (default) = the constant-rate ramp of "
                         "--travel-time. Commands on ~/jaw_command are not shaped")
    ap.add_argument("--jaw-range", default="0,1", metavar="MIN,MAX",
                    help="open fraction actually sent to the servo, as MIN,MAX. "
                         "Defaults to the full travel: the endpoints are the "
                         "calibration's measured extremes, so shortening the reach "
                         "belongs in --jaw-margin, in degrees, not in a fraction "
                         "here. Kept for a swept-sine run that needs a sub-range.")
    ap.add_argument("--jaw-backoff", type=float, default=1.0, metavar="DEG",
                    help="how far the jaws retreat from a stall before the travel "
                         "limit is set there. Enough to unload a hard stop; small "
                         "enough not to release a grip. 0 freezes them exactly where "
                         "they stopped, which keeps the servo loaded.")
    ap.add_argument("--jaw-margin", type=float, default=0.0, metavar="DEG",
                    help="degrees pulled in from EACH measured extreme before the "
                         "jaws are commanded there. 0 (default) sends the measured "
                         "travel straight through, overriding the margin recorded in "
                         "servo_calib_<tool>.json -- that margin stays in the file "
                         "for the GUI. Raise it if the open end keeps parking on "
                         "its stop and losing aperture to the travel limit.")
    ap.add_argument("--rate", type=float, default=50.0, help="command rate, Hz")
    ap.add_argument("--feedback-rate", type=float, default=15.0,
                    help="load/temperature polling rate, Hz. It is also the sample "
                         "rate of ~/jaw_measured, so it is the resolution limit on any "
                         "jaw latency measurement -- raise it to about 40 for a "
                         "latency_session run")
    ap.add_argument("--allow-topic-command", action="store_true",
                    help="also accept an open fraction (0..1) on ~/jaw_command, for "
                         "latency_excite.py's swept-sine jaw segments. OFF by default: "
                         "this servo closes on tissue. The white button is OR'd on the "
                         "OPENING side, so it can always release the jaws and can never "
                         "be overridden into closing them")
    ap.add_argument("--command-timeout", type=float, default=0.5,
                    help="s: a ~/jaw_command older than this is ignored and the jaws "
                         "HOLD. Not close -- a publisher dying mid-grasp must not become "
                         "a closing motion")
    ap.add_argument("--no-temperature-cutout", dest="temperature_cutout",
                    action="store_false",
                    help="do not release torque after a sustained warning temperature")
    ap.add_argument("--force", action="store_true",
                    help="connect even when the servo's position says this is the "
                         "other instrument's board")
    ap.add_argument("--dry-run", action="store_true",
                    help="follow the button and publish, but never open the serial "
                         "port. For checking the binding without powering a servo")
    args, _ = ap.parse_known_args()

    try:
        lo, hi = (float(v) for v in str(args.jaw_range).split(","))
    except ValueError:
        ap.error(f"--jaw-range wants MIN,MAX, got {args.jaw_range!r}")
    if not (0.0 <= lo < hi <= 1.0):
        ap.error(f"--jaw-range needs 0 <= MIN < MAX <= 1, got {lo},{hi}")
    args.jaw_range = (lo, hi)
    if args.jaw_margin < 0.0:
        ap.error(f"--jaw-margin cannot be negative, got {args.jaw_margin}")
    if args.jaw_backoff < 0.0:
        ap.error(f"--jaw-backoff cannot be negative, got {args.jaw_backoff}")
    if not (0.0 < args.button_open <= 1.0):
        ap.error(f"--button-open needs 0 < FRACTION <= 1, got {args.button_open}")
    if args.button_ease < 0.0:
        ap.error(f"--button-ease cannot be negative, got {args.button_ease}")

    if args.shm is None:
        args.shm = ARM_SHM[args.arm]
    if args.rate <= 0.0 or args.feedback_rate <= 0.0:
        ap.error("--rate and --feedback-rate must be > 0")
    if args.travel_time < 0.0:
        ap.error("--travel-time must be >= 0")

    rclpy.init(args=sys.argv)
    node = JawTouch(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
