#!/usr/bin/env python3
"""Passive diagnosis of teleop tracking speed (DIRECT_JOINT_POSITION and MOVEGROUP_SERVO_JOG).

Only subscribes, never publishes. Run it in a second terminal while teleoperating
and make a few fast moves with the teachbot:

    source /opt/ros/jazzy/setup.bash
    python3 scripts/diagnose_tracking.py --duration 20

Per joint it reports where speed is lost:
  teach err   teachbot target (teachbot joints + offsets) - measured robot position
  jog vel     velocity sent to Servo by the lerobot jog controller (Servo mode only)
  cmd vel     velocity of the position commands (/forward_position_controller/commands),
              from Servo or from lerobot's direct controller
  robot vel   measured velocity from /joint_states
  cmd lead    commanded position - measured position
Plus message rates/gaps and Servo status warnings.
"""

import argparse
import collections
import time

import numpy as np
import rclpy
from control_msgs.msg import JointJog
from moveit_msgs.msg import ServoStatus
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# Teachbot -> UR mapping as in config_ur.py: target = (teachbot + offset) * scale (scale 1).
OFFSETS_DEG = [0.0, -90.0, -90.0, 0.0, 90.0, 0.0]

JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class Diagnose(Node):
    def __init__(self):
        super().__init__("teleop_tracking_diagnose")
        qos = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointJog, "/servo_node/delta_joint_cmds", self.on_jog, qos)
        self.create_subscription(Float64MultiArray, "/forward_position_controller/commands", self.on_out, qos)
        self.create_subscription(JointState, "/joint_states", self.on_js, qos)
        self.create_subscription(ServoStatus, "/servo_node/status", self.on_status, 10)
        self.create_subscription(JointState, "/teachbot/joint_states", self.on_teach, qos)
        self.jog = []  # (t, error[6], vel[6])
        self.out = []  # (t, pos[6])
        self.js = []  # (t, pos[6], vel[6] or None)
        self.teach = []  # (t, target[6])
        self.status = collections.Counter()

    @staticmethod
    def now():
        return time.monotonic()

    def on_jog(self, m):
        idx = {n: i for i, n in enumerate(m.joint_names)}
        if not all(j in idx for j in JOINTS):
            return
        err = [m.displacements[idx[j]] if len(m.displacements) > idx[j] else np.nan for j in JOINTS]
        vel = [m.velocities[idx[j]] if len(m.velocities) > idx[j] else np.nan for j in JOINTS]
        self.jog.append((self.now(), err, vel))

    def on_out(self, m):
        if len(m.data) >= 6:
            self.out.append((self.now(), list(m.data[:6])))

    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(j in idx for j in JOINTS):
            return
        pos = [m.position[idx[j]] for j in JOINTS]
        vel = [m.velocity[idx[j]] for j in JOINTS] if len(m.velocity) == len(m.name) else None
        self.js.append((self.now(), pos, vel))

    def on_teach(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        pos = []
        for j, off in zip(JOINTS, OFFSETS_DEG):
            i = idx.get(j, idx.get(f"teachbot/{j}"))
            if i is None:
                return
            pos.append(m.position[i] + np.radians(off))
        self.teach.append((self.now(), pos))

    def on_status(self, m):
        if m.code != 0:
            self.status[f"{m.code}: {m.message}"] += 1


def rate_stats(ts):
    if len(ts) < 2:
        return "geen/te weinig berichten"
    d = np.diff(ts)
    return (
        f"{1 / d.mean():6.1f} Hz, gat max {d.max() * 1e3:6.1f} ms, "
        f"gaten >100 ms: {(d > 0.1).sum()}"
    )


def finite_diff_vel(samples):
    t = np.array([s[0] for s in samples])
    p = np.array([s[1] for s in samples])
    dt = np.diff(t)[:, None]
    dt[dt <= 0] = np.nan
    return t[1:], np.diff(p, axis=0) / dt


def latest_before(samples, times):
    """For each time, the most recent sample (positions) at or before it; NaN rows if none."""
    st = np.array([x[0] for x in samples])
    sp = np.array([x[1] for x in samples])
    idx = np.searchsorted(st, times, side="right") - 1
    out = np.full((len(times), sp.shape[1]), np.nan)
    ok = idx >= 0
    out[ok] = sp[idx[ok]]
    return out


def report(n: Diagnose):
    print("\n=== Berichtfrequenties ===")
    print(f"teachbot joint_states:               {rate_stats([s[0] for s in n.teach])}")
    print(f"delta_joint_cmds (lerobot -> Servo): {rate_stats([s[0] for s in n.jog])}")
    print(f"position commands (-> robot):        {rate_stats([s[0] for s in n.out])}")
    print(f"joint_states (robot):                {rate_stats([s[0] for s in n.js])}")
    mode = "Servo (JointJog)" if n.jog else ("direct position" if n.out else "onbekend")
    print(f"Modus: {mode}")

    if len(n.js) < 3 or (not n.jog and len(n.out) < 3):
        print("\nTe weinig data: draaide teleoperate.bash en is de teachbot ingeschakeld?")
        return

    js_t = np.array([s[0] for s in n.js])
    js_p = np.array([s[1] for s in n.js])
    if n.js[0][2] is not None:
        rob = np.abs(np.array([s[2] for s in n.js]))
    else:
        rob = np.abs(finite_diff_vel(n.js)[1])

    teach_err = None
    if len(n.teach) > 2:
        # Only samples while the robot is actually being teleoperated (target close enough);
        # a disabled teachbot sends zeros and would dominate the statistics.
        e = np.abs(latest_before(n.teach, js_t) - js_p)
        # Robot samples from before the first teachbot message are NaN rows: not active.
        active = np.zeros(len(e), dtype=bool)
        has = ~np.isnan(e).any(axis=1)
        active[has] = e[has].max(axis=1) < 1.0
        teach_err = e[active] if active.any() else None

    jog = np.abs(np.array([s[2] for s in n.jog])) if n.jog else None
    cmd = lead = None
    if len(n.out) > 2:
        cmd = np.abs(finite_diff_vel(n.out)[1])
        out_t = np.array([s[0] for s in n.out])
        out_p = np.array([s[1] for s in n.out])
        lead = np.abs(out_p - latest_before(n.js, out_t))

    def q(a, pct):
        return np.nanpercentile(a, pct, axis=0)

    print("\n=== Per joint (p95 / max) ===")
    cols = [("teach err rad", teach_err), ("jog vel rad/s", jog), ("cmd vel rad/s", cmd),
            ("robot vel", rob), ("cmd lead rad", lead)]
    print(f"{'joint':<20}" + "".join(f"{c:>17}" for c, _ in cols))
    for j, name in enumerate(JOINTS):
        def cell(a):
            if a is None or len(a) == 0:
                return f"{'-':>17}"
            return f"{q(a, 95)[j]:7.3f}/{np.nanmax(a[:, j]):7.3f}".rjust(17)

        print(f"{name:<20}" + "".join(cell(a) for _, a in cols))

    if teach_err is None:
        print("\n(teach err: geen teachbot-data, of teachbot niet ingeschakeld)")

    print("\n=== Servo status (niet-nul) ===")
    if n.status:
        for k, v in n.status.most_common():
            print(f"{v:6d}x  {k}")
    else:
        print("geen waarschuwingen")

    print(
        "\nLezen:\n"
        "- teach err groot, cmd vel op de limiet  -> snelheidslimiet (direct_max_velocity) begrenst.\n"
        "- cmd vel hoog, robot vel laag, lead groot -> robot/driver volgt niet (servoj, CPU, netwerk).\n"
        "- Servo: jog vel hoog, cmd vel laag        -> Servo begrenst/remt.\n"
        "- gaten >100 ms in de commando's           -> timeout/stops."
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=20.0)
    args = ap.parse_args()
    rclpy.init()
    node = Diagnose()
    print(f"Meten gedurende {args.duration:.0f} s: maak nu een paar snelle bewegingen met de teachbot...")
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    report(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
