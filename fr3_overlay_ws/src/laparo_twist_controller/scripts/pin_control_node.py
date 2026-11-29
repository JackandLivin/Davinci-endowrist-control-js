#!/usr/bin/env python3
"""Pin one arm's `ros2_control_node` onto its isolated CPU, once it exists.

    ros2 run laparo_twist_controller pin_control_node.py --namespace left --cpu 6

WHY THIS IS NEEDED AND WHY IT CANNOT BE A `taskset` ON THE LAUNCH
-----------------------------------------------------------------
This workstation boots with `isolcpus=managed_irq,domain,6,7` (plus `nohz_full`
and `rcu_nocbs` on the same pair). That REMOVES those cores from the general
scheduler, so a plain `ros2 launch` never places anything there -- both arms'
1 kHz FCI loops land on the shared P-cores or, worse, on the E-cores at 8-15,
next to the browser and the editor. `FR3_workstation_setup_MUST_READ.md` §4.2
is explicit that the loops belong on 6/7 and §2.1 measured 6 us of jitter there
under load.

`taskset -c 6 ros2 launch ...` works when one launch drives one arm, and that is
the documented two-terminal recipe (§5.2). It cannot express "left on 6, right
on 7" from a single launch, because both arms are children of the same command.
So the affinity is applied after the fact, per arm, by this helper.

⚠ `-a` / all threads. `ros2_control_node` runs the RT read-write loop on its own
SCHED_FIFO thread; setting only the main thread's mask leaves that one wherever
it was, which is the whole problem. `os.sched_setaffinity` is applied to every
TID under the process.

⚠ No privileges are needed: this narrows the affinity of a process owned by the
same user, which is always allowed. Isolated CPUs accept explicit placement --
that is what isolation is for.

It exits as soon as it has pinned, or after --timeout without finding anything,
and it never fails the launch: a rollout that runs unpinned is worse than one
that does not start, but it is not this script's place to decide that.
"""
from __future__ import annotations

import argparse
import os
import sys
import time


def find_control_node(namespace: str):
    """PID of the `ros2_control_node` running in `namespace`, or None.

    Matched on the command line rather than through the ROS graph: the graph
    needs a node and a discovery round trip, and this has to run before the
    controllers activate to be worth anything.
    """
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as fh:
                cmd = fh.read().decode("utf-8", "ignore").replace("\0", " ")
        except OSError:
            continue
        if "ros2_control_node" not in cmd:
            continue
        # franka.launch.py puts the node in a ROS namespace; the spawned process
        # carries it as `__ns:=/left`.
        if f"__ns:=/{namespace}" in cmd or f"__ns:={namespace}" in cmd:
            return int(pid)
    return None


def pin(pid: int, cpus: set[int]) -> int:
    """Set the affinity of every thread of `pid`. Returns how many were moved."""
    moved = 0
    task_dir = f"/proc/{pid}/task"
    try:
        tids = os.listdir(task_dir)
    except OSError:
        return 0
    for tid in tids:
        try:
            os.sched_setaffinity(int(tid), cpus)
            moved += 1
        except (OSError, ValueError):
            pass
    return moved


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--namespace", required=True, help="left / right")
    ap.add_argument("--cpu", required=True,
                    help="CPU list for this arm, e.g. '6' or '6,7'")
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--settle", type=float, default=1.0,
                    help="seconds to keep re-pinning, for threads created late")
    args, _ = ap.parse_known_args()

    cpus = {int(c) for c in args.cpu.replace(" ", "").split(",") if c != ""}
    online = os.sched_getaffinity(0) | set(range(os.cpu_count() or 0))
    unknown = cpus - online
    if unknown:
        print(f"[pin] {args.namespace}: CPU {sorted(unknown)} does not exist; "
              f"leaving the arm unpinned", file=sys.stderr)
        return 0

    deadline = time.time() + args.timeout
    pid = None
    while time.time() < deadline:
        pid = find_control_node(args.namespace)
        if pid is not None:
            break
        time.sleep(0.1)
    if pid is None:
        print(f"[pin] {args.namespace}: no ros2_control_node within "
              f"{args.timeout:.0f} s; leaving it unpinned", file=sys.stderr)
        return 0

    # Keep re-applying briefly: the RT thread and the DDS threads are created
    # after the process starts, and a thread born after the first pass would
    # inherit the parent's mask only if it was set before the clone.
    end = time.time() + args.settle
    total = 0
    while time.time() < end:
        total = pin(pid, cpus)
        time.sleep(0.05)
    print(f"[pin] {args.namespace}: ros2_control_node pid {pid} -> CPU "
          f"{sorted(cpus)} ({total} threads)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
