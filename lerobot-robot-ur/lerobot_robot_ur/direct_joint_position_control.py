"""Direct joint position streaming with velocity/acceleration limiting (no MoveIt Servo).

The teleop loop delivers absolute joint targets at ~30 Hz. A ROS timer at the controller
rate (125 Hz for a CB-series UR5) moves an internal commanded position towards the latest
target with per-joint velocity and acceleration limits, and publishes it to
/forward_position_controller/commands.

Why not MoveIt Servo: Servo integrates every cycle from the *measured* joint state, so its
output is never more than max_velocity * publish_period (~0.013 rad) ahead of the robot.
With the UR servoj lag that caps the real speed at ~0.25 rad/s. Here the commanded
position runs ahead freely, bounded only by the limits below.

Safety in this mode (Servo's collision checking is NOT active):
- velocity limit (direct_max_velocity) and acceleration limit (direct_max_acceleration)
- joint position limits (min/max_joint_positions)
- stale target (no new target for direct_stale_timeout): decelerate and hold position
- commanded position starts at the measured position, so enabling never jumps
"""

import logging
import math
import threading
import time
from typing import Any

from rclpy import qos
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray

from .config_ur import UrConfig

logger = logging.getLogger(__name__)


def step_towards(pos: float, vel: float, target: float, dt: float, v_max: float, a_max: float, kp: float):
    """One limiter step for one joint. Returns the new (position, velocity).

    Desired speed is the smallest of: the velocity limit, the speed from which we can still
    brake to the target with a_max (sqrt(2*a*|e|)), and a linear zone kp*|e| so it settles
    without chattering. The velocity then moves towards it by at most a_max*dt.
    """
    err = target - pos
    v_des = math.copysign(min(v_max, math.sqrt(2.0 * a_max * abs(err)), kp * abs(err)), err)
    dv = max(-a_max * dt, min(a_max * dt, v_des - vel))
    vel += dv
    pos += vel * dt
    return pos, vel


class DirectJointPositionControl:
    def __init__(self, node: Node, config: UrConfig, callback_group: CallbackGroup):
        self.config = config
        self._node = node
        self._callback_group = callback_group
        self._lock = threading.Lock()
        self._pos_pub = None
        self._gripper_pub = None
        self._timer = None
        self._joint_state: dict | None = None  # reference to ROS2Interface._last_joint_state
        self._target: list[float] | None = None
        self._target_time = 0.0
        self._cmd_pos: list[float] | None = None
        self._cmd_vel: list[float] | None = None
        self._last_tick: float | None = None
        self._fault_until = 0.0

    def connect(self) -> None:
        cfg = self.config.ros2_interface
        latest = qos.QoSProfile(
            durability=qos.QoSDurabilityPolicy.VOLATILE,
            reliability=qos.QoSReliabilityPolicy.RELIABLE,
            history=qos.QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._pos_pub = self._node.create_publisher(
            Float64MultiArray, cfg.joint_position_controller_commands, latest, callback_group=self._callback_group
        )
        self._gripper_pub = self._node.create_publisher(
            Float64, "/robotiq_gripper_controller/set_joint_state", latest, callback_group=self._callback_group
        )
        self._timer = self._node.create_timer(
            1.0 / cfg.direct_control_rate_hz, self._tick, callback_group=self._callback_group
        )

    def enable(self, wait_for_server_timeout_sec=1.0) -> bool:
        return True

    def disable(self, wait_for_server_timeout_sec=1.0) -> bool:
        with self._lock:
            self._target = None
        return True

    def send_action(self, action: dict[str, Any], last_joint_state: dict | None) -> dict[str, Any]:
        cfg = self.config.ros2_interface
        joint_positions = action.get("joint_positions")
        if joint_positions is None:
            # Hold (teachbot disabled): no target, so the arm brakes now and stays where it is.
            with self._lock:
                self._joint_state = last_joint_state
                self._target = None
        else:
            if len(joint_positions) != len(cfg.arm_joint_names):
                raise ValueError(
                    f"Expected {len(cfg.arm_joint_names)} joint positions, got {len(joint_positions)}."
                )
            target = [
                min(max(float(p), lo), hi)
                for p, lo, hi in zip(joint_positions, cfg.min_joint_positions, cfg.max_joint_positions, strict=True)
            ]
            with self._lock:
                self._joint_state = last_joint_state
                self._target = target
                self._target_time = time.monotonic()

        gripper_val = action.get("gripper")
        if gripper_val is not None and self._gripper_pub is not None:
            # Controller expects meters: 0.0 closed -> 0.085 open
            self._gripper_pub.publish(Float64(data=max(0.0, min(0.085, float(gripper_val)))))
        return {}

    def _measured_positions(self) -> list[float] | None:
        js = self._joint_state
        if not js or "position" not in js:
            return None
        pos = js["position"]
        names = self.config.ros2_interface.arm_joint_names
        if not all(n in pos for n in names):
            return None
        return [float(pos[n]) for n in names]

    def _tick(self) -> None:
        cfg = self.config.ros2_interface
        now = time.monotonic()
        with self._lock:
            out = self._step(cfg, now)
        if out is not None and self._pos_pub is not None:
            self._pos_pub.publish(Float64MultiArray(data=out))

    def _step(self, cfg, now: float) -> list[float] | None:
        """Advance the limiter one tick. Returns the positions to publish, or None to publish nothing."""
        target = self._target
        stale = target is None or (now - self._target_time) > cfg.direct_stale_timeout
        measured = self._measured_positions()

        if now < self._fault_until:
            # After a tracking fault: keep commanding the measured position, so the last
            # command equals where the robot is and it cannot jump when it resumes.
            return measured

        if self._cmd_pos is None:
            if stale or measured is None:
                return None  # never start moving without a fresh target
            self._cmd_pos = list(measured)
            self._cmd_vel = [0.0] * len(measured)
            self._last_tick = now
            logger.info("Direct joint position control: started from measured position.")

        dt = min(max(now - self._last_tick, 1e-4), 0.05)
        self._last_tick = now

        # Robot not following (protective stop, e-stop, controller inactive): hold the measured
        # position for a while instead of letting the command run away and jump on resume.
        if measured is not None:
            worst = max(abs(c - m) for c, m in zip(self._cmd_pos, measured))
            if worst > cfg.direct_max_tracking_error:
                logger.error(
                    f"Direct joint position control: robot is {worst:.2f} rad behind the command "
                    f"(limit {cfg.direct_max_tracking_error} rad). Holding measured position for "
                    f"{cfg.direct_fault_hold_time} s, then re-syncing."
                )
                self._cmd_pos = None
                self._cmd_vel = None
                self._fault_until = now + cfg.direct_fault_hold_time
                return measured

        if stale and all(abs(v) < 1e-4 for v in self._cmd_vel):
            # Stopped without a fresh target: release; re-sync to measured on restart.
            self._cmd_pos = None
            self._cmd_vel = None
            return None

        new_pos, new_vel = [], []
        for i, (p, v) in enumerate(zip(self._cmd_pos, self._cmd_vel)):
            if stale:
                # No (fresh) target: decelerate at the maximum rate and stop where we are.
                v -= math.copysign(min(abs(v), cfg.direct_max_acceleration * dt), v)
                p += v * dt
            else:
                p, v = step_towards(
                    p, v, target[i], dt, cfg.direct_max_velocity, cfg.direct_max_acceleration, cfg.direct_kp
                )
            new_pos.append(p)
            new_vel.append(v)
        self._cmd_pos, self._cmd_vel = new_pos, new_vel
        return new_pos

    def destroy(self) -> None:
        if self._timer is not None:
            self._timer.cancel()
            self._node.destroy_timer(self._timer)
            self._timer = None
        for attr in ("_pos_pub", "_gripper_pub"):
            pub = getattr(self, attr)
            if pub is not None:
                try:
                    self._node.destroy_publisher(pub)
                except Exception as err:
                    logger.debug(f"Ignoring publisher destroy error during shutdown: {err}")
                setattr(self, attr, None)
