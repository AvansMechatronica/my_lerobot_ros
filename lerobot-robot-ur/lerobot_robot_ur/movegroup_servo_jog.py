# Copyright 2024 . team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import logging

from control_msgs.msg import JointJog
from sensor_msgs.msg import JointState 
from std_msgs.msg import Float64
from moveit_msgs.srv import ServoCommandType
import rclpy
from rclpy import qos
from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from std_srvs.srv import SetBool
from .config_ur import UrConfig
from typing import Any
from control_msgs.action import ParallelGripperCommand
from rclpy.action import ActionClient

logger = logging.getLogger(__name__)



class Movegroup2ServoJog:
    """
    Python interface for MoveIt2 Servo.
    """

    def __init__(
        self,
        node: "Node",
        config: UrConfig,
        callback_group: "CallbackGroup",
    ):
        self.config = config
        self._node = node
        self._enabled = False   
        self._callback_group = callback_group
        self._jog_pub = None
        self._jog_pub_gripper = None

    def connect(self) -> None:
        self._jog_pub = self._node.create_publisher(
            JointJog,
            self.config.ros2_interface.servo_delta_joint_cmds,
            # Only the newest command matters: never queue up stale commands.
            qos.QoSProfile(
                durability=qos.QoSDurabilityPolicy.VOLATILE,
                reliability=qos.QoSReliabilityPolicy.RELIABLE,
                history=qos.QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            ),
            callback_group=self._callback_group,
        )

        #action server hier van de gripper
        self._jog_pub_gripper = self._node.create_publisher(
            Float64,
            "/robotiq_gripper_controller/set_joint_state",
            # Only the newest command matters: never queue up stale commands.
            qos.QoSProfile(
                durability=qos.QoSDurabilityPolicy.VOLATILE,
                reliability=qos.QoSReliabilityPolicy.RELIABLE,
                history=qos.QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            ),
            callback_group=self._callback_group,
        )

        self._pause_srv = self._node.create_client(
            SetBool, self.config.ros2_interface.servo_pause, callback_group=self._callback_group
        )
        self._cmd_type_srv = self._node.create_client(
            ServoCommandType, self.config.ros2_interface.servo_switch_command_type, callback_group=self._callback_group
        )
        self._jog_msg = JointJog()
        self._enable_req = SetBool.Request(data=False)
        self._disable_req = SetBool.Request(data=True)
        self._jog_type_req = ServoCommandType.Request(command_type=ServoCommandType.Request.JOINT_JOG)
        # Set on the first send_action, so the connect() wait does not end up in the first dt.
        self.previous_time = None
        self._previous_target = None
        self._last_enable_attempt = None

    


    def enable(self, wait_for_server_timeout_sec=1.0) -> bool:
        if not self._pause_srv.wait_for_service(timeout_sec=wait_for_server_timeout_sec):
            logger.warning("Pause service not available.")
            return False
        if not self._cmd_type_srv.wait_for_service(timeout_sec=wait_for_server_timeout_sec):
            logger.warning("Command type service not available.")
            return False
        result = self._pause_srv.call(self._enable_req)
        if not result or not result.success:
            logger.error(f"Enable failed: {getattr(result, 'message', '')}")
            self._enabled = False
            return False
        cmd_result = self._cmd_type_srv.call(self._jog_type_req)
        if not cmd_result or not cmd_result.success:
            logger.error("Switch to JOINT_JOG command type failed.")
            self._enabled = False
            return False
        logger.info("MoveIt Servo enabled.")
        self._enabled = True
        return True

    def disable(self, wait_for_server_timeout_sec=1.0) -> bool:
        if not self._pause_srv.wait_for_service(timeout_sec=wait_for_server_timeout_sec):
            logger.warning("Pause service not available.")
            return False
        result = self._pause_srv.call(self._disable_req)
        self._enabled = not (result and result.success)
        return bool(result and result.success)

    def send_action(self, action: dict[str, Any], last_joint_state: dict[str, dict[str, float]] | None) -> dict[str, Any]:
        """Convert a joint position target into a JointJog velocity command.

        velocity = feedforward + kp * (target - measured)
        The feedforward is the velocity of the teleop target itself, so the robot does not
        lag behind; the P-term only corrects the remaining error.
        """
        joint_positions = action.get("joint_positions")
        if joint_positions is None:
            # Hold (teachbot disabled): send no jog, so Servo halts on its command timeout.
            # Reset the feedforward history so re-enabling does not see a jump.
            self.previous_time = None
            self._previous_target = None
            self._send_gripper(action, last_joint_state)
            return {}
        if not last_joint_state or "position" not in last_joint_state:
            logger.warning("Joint state not available yet, skipping jog command.")
            return {}

        cfg = self.config.ros2_interface
        now = self._node.get_clock().now()
        if self.previous_time is None:
            dt = None  # first command: no valid period yet, no feedforward
        else:
            dt = (now - self.previous_time).nanoseconds / 1e9
            if dt <= 0.0:
                logger.warning("Non-positive time difference between commands, skipping jog command.")
                return {}
            dt = min(max(dt, cfg.jog_min_dt), cfg.jog_max_dt)

        current_positions = [
            float(last_joint_state["position"].get(joint_name, 0.0))
            for joint_name in cfg.arm_joint_names
        ]
        target_positions = [float(p) for p in joint_positions]
        displacements = [target - current for target, current in zip(target_positions, current_positions)]

        velocities = [cfg.jog_kp * diff for diff in displacements]

        if cfg.jog_feedforward and dt is not None and self._previous_target is not None:
            steps = [t - p for t, p in zip(target_positions, self._previous_target)]
            # A large step is a jump (e.g. teachbot enabled), not a motion: skip feedforward then.
            if max(abs(s) for s in steps) <= cfg.jog_feedforward_max_step:
                velocities = [v + s / dt for v, s in zip(velocities, steps)]

        max_vel = max(abs(vel) for vel in velocities)
        if max_vel > cfg.max_joint_jog_velocity:
            scale = cfg.max_joint_jog_velocity / max_vel
            velocities = [vel * scale for vel in velocities]

        self.jog(displacements, velocities, dt if dt is not None else 0.0, enable_if_disabled=True)

        self._send_gripper(action, last_joint_state)

        self.previous_time = now
        self._previous_target = target_positions
        return {}

    def _send_gripper(self, action: dict[str, Any], last_joint_state) -> None:
        """Send the gripper command (controller expects meters: 0.0 closed -> 0.085 open)."""
        gripper_val = None
        if "gripper" in action:
            gripper_val = float(action["gripper"])  # expected in controller units or teachbot meters
        elif last_joint_state and "gripper" in last_joint_state:
            gripper_val = float(last_joint_state["gripper"])  # teachbot reports meters (0.0 closed -> 0.085 open) gaat niet meer helemaal dicht

        if gripper_val is not None and self._jog_pub_gripper is not None:
            controller_val = max(0.0, min(0.085, gripper_val))
            self._jog_pub_gripper.publish(Float64(data=float(controller_val)))

    def jog(self, displacements, velocities, duration, enable_if_disabled=True):
        if enable_if_disabled and not self._enabled:
            # Retry at most every 2 s with a short timeout: a blocking enable() every cycle
            # would drop the teleop loop to ~1 Hz.
            now = self._node.get_clock().now()
            if self._last_enable_attempt is None or (now - self._last_enable_attempt).nanoseconds > 2e9:
                self._last_enable_attempt = now
                self.enable(wait_for_server_timeout_sec=0.1)
        self._jog_msg.header.stamp = self._node.get_clock().now().to_msg()
        self._jog_msg.header.frame_id = self.config.ros2_interface.base_link    
        self._jog_msg.joint_names = list(self.config.ros2_interface.arm_joint_names)
        # rosidl conversion expects native Python floats for sequence fields.
        self._jog_msg.displacements = [float(value) for value in displacements]
        self._jog_msg.velocities = [float(value) for value in velocities]
        self._jog_msg.duration = duration 
        #print("Publishing JointJog message:", self._jog_msg)
        self._jog_pub.publish(self._jog_msg)
        #self._jog_pub_gripper.publish(self.Float64(data=displacements[0])) 


    def destroy(self) -> None:
        pub = getattr(self, "_jog_pub", None)
        if pub is None:
            return

        try:
            pub.destroy()
        except Exception as err:
            # Avoid teardown crashes if destruction was already requested.
            logger.debug(f"Ignoring publisher destroy error during shutdown: {err}")
        finally:
            self._jog_pub = None

            ####### JOG VOOR GRIPPER
            # self._jog_grip_oub = None
