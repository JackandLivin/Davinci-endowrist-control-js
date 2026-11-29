#!/usr/bin/env python3
"""3D Systems Touch -> laparoscope tip target, clutch-relative.

Reads the shared-memory block published by Rosota-Simulator's `touch_bridge`
(240 bytes, seqlock, 1 kHz) and turns stylus motion into an absolute tip
position + shaft roll target for laparo_twist_controller running in
`input_mode: pose`.

The input handling comes from Rosota-Simulator/isaac/teleop_left_touch.py --
same block layout, same clutch button, same ratchet. The controller is NOT the
simulator's: the RCM servo lives in the 1 kHz ros2_control loop, not here.

The pen->tool MAP diverged on 2026-08-15 (see anchor_map). The simulator builds
it from world up, which throws the tool's roll away and assumes camera-up ==
world-up; roll the scope and the operator's "right" stops being the tool's
"right". This node defaults to a body-to-body map instead, which carries no
world frame at all. `--map-reference world-up` restores the simulator's.

    # terminal 1 -- the device (or tools/fake_touch_bridge.py for a dry run)
    ~/Rosota-Simulator/touch_bridge --device "Left Device" --shm touch_bridge

    # terminal 2 -- the arm
    ros2 launch laparo_twist_controller laparo_twist.launch.py \
        robot_ip:=172.16.0.3 \
        controllers_yaml:=$(ros2 pkg prefix laparo_twist_controller)/share/laparo_twist_controller/config/laparo_teleop.yaml

    # terminal 3 -- this node
    ros2 run laparo_twist_controller touch_teleop_node.py

Hold the FRONT (dark) stylus button to fly the tool; release to freeze and
re-anchor, so the workspace ratchets like a mouse. Released, the target follows
the tip until it has stopped and is then HELD at that point (StationHold): the
tool stays where it was left instead of going wherever a disturbance takes it.
The WHITE (back) button opens
the jaws, and is handled by jaw_touch_node.py -- a separate process, because it
drives a serial servo and has no business sharing a loop with the arm.

On the bimanual rig, --arm picks the stylus, the namespace and the TF prefix
together, and laparo_dual.launch.py starts one of these per arm:

    ros2 run laparo_twist_controller touch_teleop_node.py --arm right

--vla emulates what a VLA policy would feed the same controller
-------------------------------------------------------------
The policy emits the SAME quantity this node already publishes (an absolute tip
target + a roll increment), but on a chunked, low-rate schedule:

  * one target every 1/--vla-rate seconds (10 Hz), not 200 Hz. The stylus is
    sample-and-held at that rate too, so the target really is built from a
    10 Hz observation -- no 200 Hz motion sneaks through.
  * every --vla-action-steps targets (8 => 0.8 s) the anchor is re-captured on
    the robot's CURRENT pose, exactly as if the clutch had been tapped. That is
    the chunk boundary: the policy re-observes and emits deltas against the new
    observation, so whatever tracking error the last chunk left behind is
    silently folded into the new anchor.

    ros2 run laparo_twist_controller touch_teleop_node.py --vla

The re-anchor is the thing worth watching: the tip lags the command, so
re-basing on the measured tip steps the target BACKWARDS by that lag once per
chunk. `--vla-anchor-source cmd` re-anchors on the last command instead (no
step, but the lag never gets absorbed) for an A/B.
"""
from __future__ import annotations

import argparse
import mmap
import signal
import struct
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

# --- touch_bridge shared-memory block (Rosota-Simulator/touch_bridge.c) -----
SHM_MAGIC = 0x54424147
OFF_MAGIC, OFF_SEQ, OFF_BUTTONS = 0, 8, 12
OFF_POS, OFF_TF, OFF_GIMBAL, OFF_STAMP = 16, 40, 168, 192
SHM_SIZE = 240

CLUTCH_MASKS = {"front": 0x1, "back": 0x2, "any": 0x3}

# Which stylus drives which arm. The shared-memory block is the ONLY thing that
# decides this -- not the cables, not the USB ports, not the device names. If the
# arms come up swapped, swap these, and see Rosota-Simulator/tools/which_touch.py
# for a five-second check of which pen is which.
#
# The tool-frame maths is arm-independent on purpose. A_map is built from the
# CURRENT tip orientation every time the clutch is pressed, so it already carries
# whatever pose that arm is in. And the cutter's tip frame has the same
# orientation as the gripper's even though its meshes are turned 180 deg about Z
# (Rosota-Simulator/isaac/teleop_left_touch.py, ARM_CFG), so there is nothing
# handed to mirror here either.
ARM_SHM = {"left": "touch_bridge", "right": "touch_bridge_right"}


class TouchClient:
    """Seqlock-consistent reader for one touch_bridge block."""

    def __init__(self, name: str):
        path = "/dev/shm/" + name.lstrip("/").removeprefix("dev/shm/")
        try:
            self._file = open(path, "r+b")
        except FileNotFoundError:
            raise SystemExit(
                f"{path}: nothing here. Start the bridge first:\n"
                f'  ~/Rosota-Simulator/touch_bridge --device "Left Device" '
                f"--shm {name}\n"
                f"or, with no device, "
                f"python3 ~/Rosota-Simulator/tools/fake_touch_bridge.py --shm {name}")
        self.mm = mmap.mmap(self._file.fileno(), SHM_SIZE)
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
        """(position_m[3], R_stylus[3x3], buttons, gimbal[3]), or None if the
        block could not be read consistently.

        The seqlock retry used to fall out of the loop and carry on regardless,
        which had two failure modes and both of them were real. If every attempt
        found the writer mid-update, `tf` was never bound and the timer callback
        died of UnboundLocalError -- taking the node that is flying the arm with
        it. If an earlier attempt had bound it but its sequence check failed, the
        function returned a TORN sample: half of one stylus pose and half of the
        next. On the C bridge the write window is microseconds so this is rare,
        but the caller here has no way to notice either one.

        Returning None instead lets the caller hold its last command for a tick,
        which at 200 Hz is invisible and is 0.3 s inside `command_timeout`.
        """
        for _ in range(64):
            s0 = struct.unpack_from("<I", self.mm, OFF_SEQ)[0]
            if s0 & 1:
                continue
            pos = struct.unpack_from("<3d", self.mm, OFF_POS)
            tf = struct.unpack_from("<16d", self.mm, OFF_TF)
            gim = struct.unpack_from("<3d", self.mm, OFF_GIMBAL)
            btn = struct.unpack_from("<I", self.mm, OFF_BUTTONS)[0]
            if struct.unpack_from("<I", self.mm, OFF_SEQ)[0] == s0:
                break
        else:
            return None
        # column-major OpenGL layout: tf[0:3]/[4:7]/[8:11] = x/y/z axes
        rotation = np.array([[tf[0], tf[4], tf[8]],
                             [tf[1], tf[5], tf[9]],
                             [tf[2], tf[6], tf[10]]])
        return np.array(pos) * 1e-3, rotation, int(btn), np.array(gim)


def tool_frame(shaft: np.ndarray) -> np.ndarray:
    """Right-handed frame with -z = shaft axis and y = world-up projected
    perpendicular to it. Must match toolFrame() in the controller."""
    z = -shaft / np.linalg.norm(shaft)
    y = np.array([0.0, 0.0, 1.0]) - z * z[2]
    if np.linalg.norm(y) < 1e-6:                     # shaft ~vertical
        y = np.array([0.0, 1.0, 0.0]) - z * z[1]
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])


def _roll_about_z(deg: float) -> np.ndarray:
    """Rotation about the tool's own z, i.e. about the shaft."""
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def anchor_map(tip_rotation: np.ndarray, stylus_rotation: np.ndarray,
               reference: str = "tool", roll_offset_deg: float = 0.0) -> np.ndarray:
    """Pen displacement -> tip displacement. Frozen once, at the clutch press.

    `tool` (default)
        A = R_tip · R_penᵀ.  Body to body: the displacement is read in the PEN's
        own axes and replayed in the TOOL's own axes. **The map carries no world
        frame at all** -- not the robot base, not the device frame, not gravity.
        Roll the shaft 180 deg and the map rolls with it.

    `world-up`
        A = toolFrame(shaft) · R_penᵀ.  The original, and what the simulator's
        teleop still does. Identical except that the tool's roll is thrown away
        and replaced by a frame built from WORLD UP, which makes the map
        roll-independent -- and silently assumes camera-up == world-up. That
        assumption is what breaks when the scope is rolled: tilt the camera 45 deg
        and the operator's "right" no longer maps to the tool's "right".

    The two differ by EXACTLY a rotation about the shaft, nothing else:
    `shaft = -R_tip[:, 2]` by construction, so toolFrame(shaft) and R_tip share
    their z column and can only differ by the tool's roll about it. So switching
    reference changes the roll datum of the map and leaves everything else alone.

    `roll_offset_deg` turns the map about the shaft. It exists because the tip
    frame's own +y is the jaw PIN axis (verified: it equals JAW_PIN_AXIS_F
    exactly), and the jaws HINGE about that pin -- so they open in the plane
    perpendicular to it. What reads as the instrument's up/down on the endoscope
    is therefore the tool's +/-x, while the map sends the pen's +y (up) to the
    tool's +y. That is 90 deg out, which shows up as "x and y are swapped".
    Set +90 or -90 to line them up; the sign is whichever matches the camera,
    and it must match on the simulator (--map-roll-offset there too).
    """
    if reference == "tool":
        frame = tip_rotation @ _roll_about_z(roll_offset_deg)
    elif reference == "world-up":
        frame = tool_frame(-tip_rotation[:, 2]) @ _roll_about_z(roll_offset_deg)
    else:
        raise ValueError(f"unknown map reference {reference!r}")
    return frame @ stylus_rotation.T


def quat_from_matrix(m: np.ndarray):
    """(x, y, z, w) from a rotation matrix."""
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
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def wrap(angle: float) -> float:
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


class StationHold:
    """Where the target sits while nobody is flying the tool.

    Until 2026-11-22 the released target simply WAS the measured tip, every tick.
    That stops the tool, and it also means the position loop has nothing to do:
    its error is zero by construction, so whatever moves the tip moves the target
    with it. On 2026-11-19 a leak from the posture term did, and the right tip
    went 32 mm in 6 s with the pen lying on the desk (HISTORY 23). The leak is
    fixed in the controller; this is the second line, for the next one.

    So: follow the tip for `settle` seconds after a release -- long enough for the
    controller to bring it to rest: let go at the 5 cm/s limit, the tip is under
    1 mm/s after 0.42 s and under 0.1 mm/s after 0.60 s -- then freeze the target
    there. From then on the controller is HOLDING a point,
    exactly as it does while the clutch is held and the hand is still.

    A held point must never turn into a place the arm flies back to. Two things
    make sure of that. `restart()` is called whenever this node was not the one
    deciding where the arm goes (it was blocked, or the controller was returning
    home), so the hold starts over from the tip. And if the tip is ever found
    more than `radius` from the held point, the hold lets go and starts over as
    well: something is moving the arm that this node does not know about, and
    pulling against it is the wrong answer.

    No ROS in here on purpose: sim_validation/release_drift.py drives this very
    class against the transcribed controller.
    """

    def __init__(self, settle: float, radius: float):
        # Negative settle = follow for ever, i.e. the behaviour before this class.
        self.settle = float("inf") if settle < 0.0 else float(settle)
        # Non-positive radius = never let go.
        self.radius = float(radius) if radius > 0.0 else float("inf")
        self.follow_until = None      # None: a follow window opens at the next update
        self.point = None             # the held point, once frozen

    def restart(self):
        """Forget the held point; follow the tip afresh from the next update."""
        self.follow_until = None
        self.point = None

    def update(self, now: float, tip: np.ndarray):
        """(target, let_go) for this tick. `now` is any monotonic clock in seconds;
        `let_go` is the distance [m] the tip was found from the held point when
        the hold gave up on it, else None."""
        if self.follow_until is None:
            self.follow_until = now + self.settle
        let_go = None
        if self.point is not None:
            distance = float(np.linalg.norm(tip - self.point))
            if distance > self.radius:
                let_go = distance
                self.point = None
                self.follow_until = now + self.settle
        if self.point is None:
            if now < self.follow_until:
                return tip.copy(), let_go
            self.point = tip.copy()
        return self.point.copy(), let_go


class TouchTeleop(Node):
    def __init__(self, args):
        super().__init__("touch_teleop")
        self.args = args
        self.touch = TouchClient(args.shm)
        self.clutch_mask = CLUTCH_MASKS[args.clutch_button]

        self.tip_position = None          # measured, from the controller
        self.tip_rotation = None
        self.clutch = False
        self.anchor_touch = np.zeros(3)
        self.anchor_cmd = np.zeros(3)
        self.a_map = np.eye(3)
        self.p_cmd = None
        self.roll_twist = 0.0        # accumulated pen twist since press [rad]
        self.hold = StationHold(args.release_settle, args.release_hold_radius)
        self.rotation_prev = np.eye(3)
        self.step_index = 0          # VLA: position within the current chunk

        self.parking = False          # set while the arm is returning home
        # Starts BLOCKED. The startup conflict check needs a moment for discovery,
        # and publishing during that moment is exactly the thing being guarded
        # against -- a second node would drive the arm for a second and a half
        # before being told it may not. main() clears this once the check passes.
        self.blocked = True
        self.homing_active = None     # None = the controller has not said yet
        self.create_subscription(
            Bool, args.homing_topic, self._on_homing,
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.return_home = self.create_client(Trigger, args.return_home_service)

        self.create_subscription(PoseStamped, args.tip_topic, self._on_tip,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseStamped, args.target_topic,
                                         qos_profile_sensor_data)
        self.roll_pub = self.create_publisher(Vector3Stamped, args.roll_topic,
                                              qos_profile_sensor_data)
        rate = args.vla_rate if args.vla else args.rate
        self.create_timer(1.0 / rate, self._tick_vla if args.vla else self._tick)
        if not args.allow_shared_target:
            self.create_timer(1.0, self._watch_for_conflicts)
        self.get_logger().info(
            f"{(args.arm or 'single').upper()} arm: reading /dev/shm/{args.shm}, "
            f"driving {args.target_topic}, clutch = {args.clutch_button} button, "
            f"scale = {args.scale:.3f}, roll scale = {args.roll_scale:.2f}")
        if args.vla:
            self.get_logger().info(
                f"VLA EMULATION: {rate:.1f} Hz targets, re-anchor every "
                f"{args.vla_action_steps} steps ({args.vla_action_steps / rate:.2f} s) "
                f"on the {args.vla_anchor_source}, roll "
                f"{'re-anchored too (clutch pulse)' if args.vla_clutch_pulse else 'continuous'}")
        self.get_logger().info(f"waiting for {args.tip_topic} ...")

    def _on_tip(self, msg: PoseStamped):
        first = self.tip_position is None
        self.tip_position = np.array([msg.pose.position.x, msg.pose.position.y,
                                      msg.pose.position.z])
        self.tip_rotation = matrix_from_quat(
            msg.pose.orientation.x, msg.pose.orientation.y,
            msg.pose.orientation.z, msg.pose.orientation.w)
        if first:
            self.get_logger().info("tip pose received - hold the front button to fly")

    def _on_homing(self, msg: Bool):
        self.homing_active = bool(msg.data)

    def conflicting_publishers(self):
        """Anyone else driving this arm? [(topic, how many others), ...].

        The controller takes whichever target message arrived LAST, so a second
        publisher does not blend with this one -- it alternates with it. Two
        nodes at 200 Hz each make the target flip between them hundreds of times
        a second, which reads as the arm lurching toward the operator's target
        and snapping back, with a high-frequency whine on top. That is not a
        theoretical failure: a pair of leftover test nodes did exactly this to
        the left arm, and it cost a session to find because everything looked
        correctly configured. Nothing about the arm was wrong; there were simply
        three of us talking to it.

        `count_publishers` includes our own, hence the -1.
        """
        return [(topic, count - 1)
                for topic in (self.args.target_topic, self.args.roll_topic)
                if (count := self.count_publishers(topic)) > 1]

    def _watch_for_conflicts(self):
        """Someone else can start up long after we did, so this keeps looking."""
        conflicts = self.conflicting_publishers()
        if conflicts and not self.blocked:
            self.blocked = True
            detail = ", ".join(f"{t} (+{n})" for t, n in conflicts)
            self.get_logger().error(
                f"ANOTHER NODE STARTED DRIVING THIS ARM: {detail}. Publishing stopped -- "
                f"fighting over the target is worse than letting go. The controller's "
                f"command_timeout will bring the arm to a stop. Find it with "
                f"'ros2 topic info {self.args.target_topic} --verbose' and kill it.")
        elif not conflicts and self.blocked:
            self.blocked = False
            # Force a fresh anchor: resuming mid-hold would apply the stylus
            # displacement accumulated while we were not driving.
            self.clutch = False
            # ... and a fresh hold: whoever else was driving may have left the tool
            # somewhere else, and the old held point must not pull it back.
            self.hold.restart()
            self.get_logger().info("sole publisher again - press the clutch to resume")

    def park(self, timeout: float) -> bool:
        """Ask the controller to fly the tool back to where it started, and wait.

        Runs on the way out, after the spin loop has stopped: the controller
        ignores the teleop stream while homing, but publishing at it anyway
        would leave a stale target sitting in its buffer for the next run.
        """
        self.parking = True
        if not self.return_home.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning(
                f"{self.args.return_home_service} is not there - leaving the arm where it is. "
                f"(Is the controller still running? It is what performs the return.)")
            return False

        future = self.return_home.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None or not future.result().success:
            reason = "no response" if future.result() is None else future.result().message
            self.get_logger().warning(f"return_home refused: {reason}")
            return False
        self.get_logger().info("returning to the start pose - hands off the arm")

        # The status topic is latched, so the FIRST sample after subscribing is
        # whatever it was before this request. Wait for it to go True before
        # treating a False as "finished", or the latched False ends the wait
        # immediately and the process exits mid-motion.
        started = time.time()
        self.homing_active = None
        while time.time() - started < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.homing_active:
                break
        else:
            self.get_logger().warning("the controller never reported homing; exiting anyway")
            return False

        while time.time() - started < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.homing_active is False:
                self.get_logger().info(f"back at the start pose after "
                                       f"{time.time() - started:.1f} s")
                return True
        self.get_logger().warning(
            f"still homing after {timeout:.0f} s - exiting. The controller stops on its own "
            f"timeout; the arm is not left driving.")
        return False

    def _achieved_roll(self) -> float:
        shaft = -self.tip_rotation[:, 2]
        local = tool_frame(shaft).T @ self.tip_rotation
        return float(np.arctan2(local[1, 0], local[0, 0]))

    def _hold_station(self):
        """The target while the clutch is released: see StationHold."""
        self.p_cmd, let_go = self.hold.update(time.monotonic(), self.tip_position)
        if let_go is not None:
            self.get_logger().warning(
                f"the tip is {let_go * 1e3:.1f} mm from the point it was being held at, "
                f"with the clutch released - letting go and holding where it is now. "
                f"Something else moved the arm (a push, or a controller motion this "
                f"node was not told about).", throttle_duration_sec=2.0)

    def _tick(self):
        if self.tip_position is None or self.parking or self.blocked:
            return
        sample = self.touch.read()
        if sample is None:            # writer mid-update; hold for one tick
            return
        position, rotation, buttons, gimbal = sample
        pressed = bool(buttons & self.clutch_mask)
        shaft = -self.tip_rotation[:, 2]          # flange -> tip

        if self.homing_active:
            # The controller is flying the tool home (park_arms.py does this with
            # the teleop still up) and ignores this stream until it is there. The
            # stream it picks up again must be the tip, not a point held from
            # before the return and not a press made during it: either would send
            # the arm straight back out. A button still down when the return ends
            # counts as a new press, anchored there.
            pressed = False
            self.hold.restart()

        if pressed and not self.clutch:
            # Press: capture the anchor and freeze the pen->tool map at this
            # instant. Anchored on the COMMAND, not the measured tip, so the
            # standing tracking offset is not re-baked into every press.
            self.anchor_touch = position.copy()
            self.anchor_cmd = (self.p_cmd if self.p_cmd is not None
                               else self.tip_position).copy()
            self.a_map = anchor_map(self.tip_rotation, rotation,
                                    self.args.map_reference,
                                    self.args.map_roll_offset)
            self.rotation_prev = rotation.copy()
            self.roll_twist = 0.0
            self.get_logger().info(
                f"clutch ENGAGED  anchor tip {np.round(self.anchor_cmd, 4).tolist()}  "
                f"pen -z(point) -> {np.round(self.a_map @ [0, 0, -1.0], 3).tolist()} "
                f"(= shaft axis)")
        elif not pressed and self.clutch:
            # Release: stop where the tip physically is. Leaving the target
            # ahead of the tip would keep commanding the remaining travel.
            self.p_cmd = self.tip_position.copy()
            self.roll_twist = 0.0
            self.hold.restart()
            self.get_logger().info(
                f"clutch RELEASED tip STOPPED at {np.round(self.p_cmd, 4).tolist()}")
        self.clutch = pressed

        if self.clutch:
            self.p_cmd = self.anchor_cmd + self.args.scale * (
                self.a_map @ (position - self.anchor_touch))
            # Pen twist about its OWN pointing axis, from the incremental
            # rotation expressed in the pen frame. gimbal[2] is not used: on
            # this device it carries the opposite sign to this extraction
            # (Rosota-Simulator measured +77.3 vs -77.2 deg for one twist), and
            # it is the transform convention everything downstream expects.
            rel = self.rotation_prev.T @ rotation
            dphi_z = np.arctan2(rel[1, 0] - rel[0, 1], rel[0, 0] + rel[1, 1])
            self.rotation_prev = rotation.copy()
            self.roll_twist += -self.args.roll_scale * dphi_z   # -z = pointing axis
        else:
            # Released: follow the tip until it has stopped, then hold that point,
            # so the tool stays put and the next press anchors on where it is.
            self._hold_station()
            self.roll_twist = 0.0

        self._publish(shaft, self.clutch)

    def _tick_vla(self):
        """One VLA action step: a 10 Hz sample-and-hold of the same mapping,
        with the anchor re-captured once per action chunk."""
        if self.tip_position is None or self.parking or self.blocked:
            return
        args = self.args
        sample = self.touch.read()
        if sample is None:            # writer mid-update; hold for one tick
            return
        position, rotation, buttons, _ = sample
        pressed = bool(buttons & self.clutch_mask)
        shaft = -self.tip_rotation[:, 2]

        if self.homing_active:        # as in _tick: hand back the tip, nothing else
            pressed = False
            self.hold.restart()

        if not pressed:
            # Outside a chunk the policy is not driving: hold station (follow the
            # tip to rest, then hold that point) and arm the next press to start
            # a fresh chunk.
            if self.clutch:
                self.get_logger().info("VLA stream PAUSED (button released)")
                self.hold.restart()
            self.clutch = False
            self.step_index = 0
            self._hold_station()
            self.roll_twist = 0.0
            self._publish(shaft, clutch=False)
            return

        first = not self.clutch
        # Accumulate the pen twist over the elapsed action step BEFORE the
        # anchor moves: at 10 Hz `rotation_prev` is the previous action step, so
        # re-basing it first would throw away a whole step of twist.
        if not first:
            rel = self.rotation_prev.T @ rotation
            dphi_z = np.arctan2(rel[1, 0] - rel[0, 1], rel[0, 0] + rel[1, 1])
            self.roll_twist += -args.roll_scale * dphi_z
        self.rotation_prev = rotation.copy()

        publish_clutch = True
        if first or self.step_index % args.vla_action_steps == 0:
            # Chunk boundary == a clutch tap. The policy re-observes here, so the
            # anchor is whatever pose it observes; every delta in the next chunk
            # is measured from this instant.
            base = (self.tip_position if args.vla_anchor_source == "tip"
                    else (self.p_cmd if self.p_cmd is not None else self.tip_position))
            jump = (0.0 if self.p_cmd is None
                    else float(np.linalg.norm(base - self.p_cmd)))
            self.anchor_touch = position.copy()
            self.anchor_cmd = base.copy()
            self.a_map = anchor_map(self.tip_rotation, rotation, args.map_reference,
                                    args.map_roll_offset)
            if args.vla_clutch_pulse:
                # Drop the accumulated roll and tell the controller to re-anchor
                # its own parallel-transported roll reference, the way a real
                # clutch tap does. Costs one action step of roll, which is why
                # it is not the default: the roll channel is already an
                # increment, so it needs no re-anchoring to stay consistent.
                self.roll_twist = 0.0
                publish_clutch = False
            self.step_index = 0
            self.get_logger().info(
                f"VLA chunk RE-ANCHOR  tip {np.round(base, 4).tolist()}  "
                f"target step {jump * 1e3:.2f} mm")
        self.clutch = True
        self.step_index += 1

        self.p_cmd = self.anchor_cmd + args.scale * (
            self.a_map @ (position - self.anchor_touch))
        self._publish(shaft, clutch=publish_clutch)

    def _publish(self, shaft: np.ndarray, clutch: bool):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.args.base_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.p_cmd
        # Orientation is informational only: the controller derives pitch/yaw
        # from the RCM and takes roll from ~/roll_command, which is an
        # INCREMENT it parallel-transports along the shaft. Sending an absolute
        # roll against a world-up frame (as this node first did) makes a pivot
        # command roll at nearly 1:1 with no pen twist at all.
        x, y, z, w = quat_from_matrix(tool_frame(shaft))
        msg.pose.orientation.x = x
        msg.pose.orientation.y = y
        msg.pose.orientation.z = z
        msg.pose.orientation.w = w
        self.pub.publish(msg)

        roll = Vector3Stamped()
        roll.header.stamp = msg.header.stamp
        roll.vector.x = float(self.roll_twist)
        roll.vector.y = 1.0 if clutch else 0.0
        self.roll_pub.publish(roll)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=tuple(ARM_SHM), default=None,
                    help="bimanual rig: pick this arm's stylus, namespace and TF "
                         "prefix in one go (laparo_dual.launch.py passes it). "
                         "Omitted = the single-arm layout: the left stylus, no "
                         "namespace, unprefixed frames. Every default below can "
                         "still be overridden individually.")
    ap.add_argument("--shm", default=None,
                    help="shared-memory block; default follows --arm "
                         "(left = touch_bridge, right = touch_bridge_right)")
    ap.add_argument("--controller", default="laparo_joint_velocity_controller",
                    help="controller node name the topics hang off. Default since "
                         "2026-08-15. Pass 'laparo_twist_controller' for the older "
                         "Cartesian-velocity bring-up; both controllers speak the same "
                         "messages, only the node name differs. Ignored for any topic "
                         "given explicitly.")
    ap.add_argument("--scale", type=float, default=1.0 / 3.0,
                    help="stylus -> tool motion scale (1.0 = position matched)")
    ap.add_argument("--roll-scale", type=float, default=1.0,
                    help="pen twist -> shaft roll ratio; 0 disables, negative flips")
    ap.add_argument("--clutch-button", choices=tuple(CLUTCH_MASKS), default="front")
    ap.add_argument("--map-roll-offset", type=float, default=0.0,
                    help="deg: turn the pen->tool map about the shaft. The tip frame's "
                         "+y is the jaw PIN axis and the jaws hinge about it, so the "
                         "instrument's visual up/down is the tool's +/-x -- 90 deg from "
                         "where the pen's +y lands. If x and y feel swapped, try +90 or "
                         "-90. MUST match the simulator's --map-roll-offset.")
    ap.add_argument("--map-reference", choices=("tool", "world-up"), default="tool",
                    help="frame the pen->tool map is built in at each clutch press. "
                         "'tool' (default since 2026-08-15) is body-to-body and carries "
                         "no world frame, so the mapping rolls with the shaft and survives "
                         "a tilted camera. 'world-up' is the original behaviour, which "
                         "builds the map from world up and is therefore roll-independent "
                         "-- it assumes camera-up == world-up.")
    ap.add_argument("--rate", type=float, default=200.0, help="publish rate, Hz")
    ap.add_argument("--release-settle", type=float, default=0.7,
                    help="s the target keeps following the measured tip after the "
                         "clutch is released, before it is frozen there and held. The "
                         "controller needs 0.6 s to stop the tip from full speed. "
                         "Negative = follow for as long as the clutch is off, which is "
                         "what this node did until 2026-11-22: the tool then goes "
                         "wherever a disturbance takes it")
    ap.add_argument("--release-hold-radius", type=float, default=0.005,
                    help="m. If the tip is found further than this from the point being "
                         "held with the clutch released, the hold lets go and starts "
                         "over where the tip is. Holding is for small disturbances; a "
                         "large displacement means something else is moving the arm. "
                         "0 = never let go")
    ap.add_argument("--vla", action="store_true",
                    help="emulate a VLA policy: low-rate chunked targets instead of "
                         "the continuous 200 Hz teleop stream")
    ap.add_argument("--vla-rate", type=float, default=10.0,
                    help="[--vla] action rate, Hz; the stylus is sampled at this rate too")
    ap.add_argument("--vla-action-steps", type=int, default=8,
                    help="[--vla] actions per chunk; the anchor re-captures at each boundary")
    ap.add_argument("--vla-anchor-source", choices=("tip", "cmd"), default="tip",
                    help="[--vla] re-anchor on the MEASURED tip (what a policy observes, "
                         "default) or on the last command (no step, but the tracking lag "
                         "is never absorbed)")
    ap.add_argument("--vla-clutch-pulse", action="store_true",
                    help="[--vla] also re-anchor the roll at each chunk boundary, by "
                         "dropping the clutch flag for one action step")
    ap.add_argument("--base-frame", default=None,
                    help="default follows --arm, e.g. right_fr3_link0")
    ap.add_argument("--tip-topic", default=None)
    ap.add_argument("--target-topic", default=None)
    ap.add_argument("--roll-topic", default=None)
    ap.add_argument("--homing-topic", default=None)
    ap.add_argument("--return-home-service", default=None)
    ap.add_argument("--allow-shared-target", action="store_true",
                    help="permit another node to publish to the same target topic. "
                         "OFF by default: the controller takes whichever message "
                         "arrived last, so two publishers alternate rather than blend, "
                         "and the arm lurches and whines. Use only when handing the arm "
                         "to a policy on purpose")
    ap.add_argument("--no-park", dest="park", action="store_false",
                    help="exit immediately on Ctrl-C instead of first flying the tool "
                         "back to the pose the controller activated at")
    ap.add_argument("--park-timeout", type=float, default=40.0,
                    help="seconds to wait for the return before exiting anyway. The "
                         "controller has its own homing_timeout and stops by itself, so "
                         "giving up here never leaves the arm driving")
    args, ros_args = ap.parse_known_args()

    # Resolve the --arm preset. Done after parsing rather than with argparse
    # defaults so an explicit flag always wins over the preset: on a bimanual
    # rig the presets are what you want 99% of the time, but pointing one arm's
    # teleop at a hand-started bridge is exactly the debugging move that has to
    # stay possible.
    prefix = f"{args.arm}_" if args.arm else ""
    namespace = f"/{args.arm}" if args.arm else ""
    if args.shm is None:
        args.shm = ARM_SHM[args.arm] if args.arm else ARM_SHM["left"]
    if args.base_frame is None:
        args.base_frame = f"{prefix}fr3_link0"
    for name, topic in (("tip_topic", "tip_pose"),
                        ("target_topic", "target_pose"),
                        ("roll_topic", "roll_command"),
                        ("homing_topic", "homing_active"),
                        ("return_home_service", "return_home")):
        if getattr(args, name) is None:
            setattr(args, name, f"{namespace}/{args.controller}/{topic}")
    # Every --vla-* knob is read only inside _tick_vla, so accepting one without
    # --vla silently runs the plain 200 Hz teleop and looks like a passing test.
    if not args.vla:
        given = [f"--{name.replace('_', '-')}"
                 for name in ("vla_rate", "vla_action_steps", "vla_anchor_source")
                 if getattr(args, name) != ap.get_default(name)]
        if args.vla_clutch_pulse:
            given.append("--vla-clutch-pulse")
        if given:
            ap.error(f"{', '.join(given)} does nothing without --vla")
    if args.vla and (args.vla_rate <= 0.0 or args.vla_action_steps < 1):
        ap.error("--vla-rate must be > 0 and --vla-action-steps >= 1")
    if args.vla and 1.0 / args.vla_rate > 0.3:
        # The controller's command_timeout (laparo_teleop.yaml) declares the
        # stream dead past this and coasts to a stop between actions.
        ap.error(f"--vla-rate {args.vla_rate} Hz is slower than the controller's "
                 f"0.3 s command_timeout; raise command_timeout to test it")

    rclpy.init(args=sys.argv)
    node = TouchTeleop(args)

    # Ctrl-C has to be caught HERE rather than left to rclpy's handler. The
    # default one tears the context down, and the park sequence still needs a
    # live context to call the service and wait on the status topic. A second
    # Ctrl-C during the park re-raises the default behaviour and leaves
    # immediately, so an operator who wants out is never trapped.
    stopping = {"now": False}

    def on_sigint(_signum, _frame):
        if stopping["now"]:
            raise KeyboardInterrupt
        stopping["now"] = True

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    # Discovery is not instant: a publisher that already exists takes a moment to
    # show up. Spin briefly before deciding, or the check passes on every start.
    settle = time.time() + 1.5
    while rclpy.ok() and time.time() < settle and not stopping["now"]:
        rclpy.spin_once(node, timeout_sec=0.05)
    conflicts = [] if args.allow_shared_target else node.conflicting_publishers()
    if conflicts:
        detail = "\n".join(f"  {topic}: {n} other publisher(s)" for topic, n in conflicts)
        node.get_logger().fatal(
            f"another node is already driving this arm:\n{detail}\n"
            f"Refusing to start. Two publishers do not blend -- the controller takes "
            f"whichever message arrived last, so the target alternates and the arm "
            f"lurches and whines.\n"
            f"Find it:  ros2 topic info {args.target_topic} --verbose\n"
            f"          ps -ef | grep touch_teleop\n"
            f"Override with --allow-shared-target if this is deliberate.")
        node.destroy_node()
        rclpy.shutdown()
        return

    node.blocked = False
    node.get_logger().info("sole publisher for this arm - driving")

    try:
        while rclpy.ok() and not stopping["now"]:
            rclpy.spin_once(node, timeout_sec=0.05)
        if args.park and rclpy.ok():
            node.park(args.park_timeout)
    except KeyboardInterrupt:
        node.get_logger().warning("interrupted - leaving the arm where it is")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
