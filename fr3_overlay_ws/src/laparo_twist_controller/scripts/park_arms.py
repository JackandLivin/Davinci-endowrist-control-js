#!/usr/bin/env python3
"""Fly the tools back to where their controllers activated, and wait for it.

    ros2 run laparo_twist_controller park_arms.py                # both arms
    ros2 run laparo_twist_controller park_arms.py --arms left    # one
    ros2 run laparo_twist_controller park_arms.py --arms ''      # single-arm layout

This is the shutdown ritual for a launch-file run. Ctrl-C on `ros2 launch` will
NOT do it for you: launch signals every process at once, so the controller --
the thing that performs the return -- starts shutting down in the same instant
the request would arrive. Park first, watch it report done, then Ctrl-C.

touch_teleop_node.py does the same thing on its own Ctrl-C, which covers the
case where the teleop runs in its own terminal (the single-arm layout in
README section 8). This script exists for the case where it does not.

Exit status is 0 only if every arm actually reported that it got home, so it
chains safely:

    ros2 run laparo_twist_controller park_arms.py && echo "safe to Ctrl-C"
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class Parker(Node):
    def __init__(self, namespaces, timeout, controller="laparo_twist_controller"):
        super().__init__("park_arms")
        self.timeout = timeout
        self.arms = {}
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        for ns in namespaces:
            base = f"{ns}/{controller}"
            self.arms[ns or "/"] = {
                "client": self.create_client(Trigger, f"{base}/return_home"),
                "active": None,
                "base": base,
            }
            self.create_subscription(
                Bool, f"{base}/homing_active", self._make_cb(ns or "/"), latched)

    def _make_cb(self, key):
        def cb(msg: Bool):
            self.arms[key]["active"] = bool(msg.data)
        return cb

    def park_all(self) -> bool:
        started = {}
        for key, arm in self.arms.items():
            if not arm["client"].wait_for_service(timeout_sec=3.0):
                self.get_logger().error(
                    f"{arm['base']}/return_home is not there - is that controller running?")
                continue
            # The status topic is latched, so whatever is sitting on it now is
            # from BEFORE this request. Clear it, or a stale False reads as
            # "already finished" and this returns while the arm is still moving.
            arm["active"] = None
            future = arm["client"].call_async(Trigger.Request())
            started[key] = future

        for key, future in started.items():
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            result = future.result()
            if result is None or not result.success:
                reason = "no response" if result is None else result.message
                self.get_logger().error(f"{key}: return_home refused: {reason}")
                started[key] = None
        started = {k: v for k, v in started.items() if v is not None}
        if not started:
            return False

        self.get_logger().info(
            f"returning {', '.join(started)} to the activation pose - hands off the arms")
        deadline = time.time() + self.timeout
        pending = set(started)
        seen_moving = set()
        while pending and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            for key in list(pending):
                active = self.arms[key]["active"]
                if active:
                    seen_moving.add(key)
                elif active is False and key in seen_moving:
                    self.get_logger().info(f"{key}: home")
                    pending.discard(key)
        for key in pending:
            self.get_logger().warning(
                f"{key}: still homing at the {self.timeout:.0f} s cutoff. The controller has "
                f"its own homing_timeout and stops by itself; check its log before Ctrl-C.")
        return not pending


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arms", default="left,right",
                    help="comma-separated namespaces. Pass an empty string for the "
                         "single-arm layout, which has no namespace")
    ap.add_argument("--timeout", type=float, default=40.0, help="seconds")
    ap.add_argument("--controller", default="laparo_joint_velocity_controller",
                    help="controller node name the return_home service hangs off. Default "
                         "since 2026-08-15. Pass 'laparo_twist_controller' for the older "
                         "Cartesian-velocity bring-up.")
    args, _ = ap.parse_known_args()

    namespaces = [("" if a.strip() in ("", "/") else "/" + a.strip().lstrip("/"))
                  for a in args.arms.split(",")] if args.arms.strip() else [""]

    rclpy.init(args=sys.argv)
    node = Parker(namespaces, args.timeout, args.controller)
    try:
        ok = node.park_all()
    except KeyboardInterrupt:
        node.get_logger().warning("interrupted - the controller stops on its own timeout")
        ok = False
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
