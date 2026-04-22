#!/usr/bin/env python3
"""
IMU to Joint Bridge Node (H3 Reference Architecture).

This node bridges IMU data or processed joint angles to a ROS 2 Joint Trajectory Controller.
It supports:
1. imu_axis: Subscribes to raw IMU data and maps an Euler axis.
2. joint_angle_topic: Subscribes to a single Float64 topic.
3. multi_joint_topics: Subscribes to multiple Float64 topics and maps them to multiple joints.

It also ensures the controller is active and captures the startup pose from joint_states.
"""

import math
from typing import Dict, List, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from imu_msgs.msg import IMUDataArray
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectoryPoint


def _as_list(value) -> List:
    if value is None:
        return []
    if isinstance(value, list):
        return value
    return [value]


class ImuJointBridge(Node):
    """
    Bridge between human sensing data and robot controllers.
    """

    def __init__(self):
        super().__init__("imu_joint_bridge")

        # --- Parameters ---
        # Controller configuration
        self.declare_parameter("controller_ns", "")
        self.declare_parameter("controller_name", "ankle_trajectory_controller")
        self.declare_parameter("controller_manager", "")
        self.declare_parameter("switch_timeout", 1.0)
        self.declare_parameter("activate_on_startup", True)

        # Joint configuration
        self.declare_parameter("joints", ["ankle_joint"])
        self.declare_parameter("joint_states_topic", "joint_states")
        self.declare_parameter("command_duration", 0.12)
        self.declare_parameter("update_rate", 100.0)

        # Input Mode: "imu_axis", "joint_angle_topic", or "multi_joint_topics"
        self.declare_parameter("input_mode", "joint_angle_topic")
        
        # Mode 1: imu_axis
        self.declare_parameter("imu_topic", "/xsens_imu_data")
        self.declare_parameter("imu_id", "")
        self.declare_parameter("source_axis", "pitch")

        # Mode 2: joint_angle_topic
        self.declare_parameter("joint_angle_topic", "/right_ankle_angle")
        self.declare_parameter("joint_angle_in_degrees", True)

        # Mode 3: multi_joint_topics
        self.declare_parameter("target_joints", ["ankle_joint"])
        self.declare_parameter("joint_angle_topics", ["/right_ankle_angle"])
        self.declare_parameter("signs", [1.0])
        self.declare_parameter("scales", [1.0])
        self.declare_parameter("offset_rads", [0.0])
        self.declare_parameter("min_position_rads", [-0.52])
        self.declare_parameter("max_position_rads", [0.52])

        # Single joint fallback/legacy mapping
        self.declare_parameter("target_joint", "ankle_joint")
        self.declare_parameter("sign", 1.0)
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("offset_rad", 0.0)
        self.declare_parameter("use_relative_to_startup", True)
        self.declare_parameter("min_position_rad", -0.52)
        self.declare_parameter("max_position_rad", 0.52)
        self.declare_parameter("low_pass_alpha", 0.15)

        # --- Retrieve parameters ---
        self.controller_ns = str(self.get_parameter("controller_ns").value).rstrip("/")
        self.controller_name = str(self.get_parameter("controller_name").value)
        self.controller_manager = str(self.get_parameter("controller_manager").value).rstrip("/")
        if not self.controller_manager:
            ns_prefix = self.controller_ns + "/" if self.controller_ns else ""
            self.controller_manager = f"{ns_prefix}controller_manager"

        self.switch_timeout = float(self.get_parameter("switch_timeout").value)
        self.activate_on_startup = bool(self.get_parameter("activate_on_startup").value)

        self.joints: List[str] = _as_list(self.get_parameter("joints").value)
        self.joint_states_topic = str(self.get_parameter("joint_states_topic").value).strip()
        if not self.joint_states_topic.startswith("/") and self.controller_ns:
            self.joint_states_topic = f"{self.controller_ns}/{self.joint_states_topic}"

        self.command_duration = float(self.get_parameter("command_duration").value)
        self.update_rate = float(self.get_parameter("update_rate").value)

        self.input_mode = str(self.get_parameter("input_mode").value).lower()
        self.low_pass_alpha = float(self.get_parameter("low_pass_alpha").value)

        # Mode-specific parameters
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.imu_id = str(self.get_parameter("imu_id").value)
        self.source_axis = str(self.get_parameter("source_axis").value).lower()

        self.joint_angle_topic = str(self.get_parameter("joint_angle_topic").value)
        self.joint_angle_in_degrees = bool(self.get_parameter("joint_angle_in_degrees").value)

        self.target_joints: List[str] = _as_list(self.get_parameter("target_joints").value)
        self.joint_angle_topics: List[str] = _as_list(self.get_parameter("joint_angle_topics").value)
        self.signs: List[float] = [float(x) for x in _as_list(self.get_parameter("signs").value)]
        self.scales: List[float] = [float(x) for x in _as_list(self.get_parameter("scales").value)]
        self.offset_rads: List[float] = [float(x) for x in _as_list(self.get_parameter("offset_rads").value)]
        self.min_position_rads: List[float] = [float(x) for x in _as_list(self.get_parameter("min_position_rads").value)]
        self.max_position_rads: List[float] = [float(x) for x in _as_list(self.get_parameter("max_position_rads").value)]

        self.target_joint = str(self.get_parameter("target_joint").value)
        self.sign = float(self.get_parameter("sign").value)
        self.scale = float(self.get_parameter("scale").value)
        self.offset_rad = float(self.get_parameter("offset_rad").value)
        self.use_relative_to_startup = bool(self.get_parameter("use_relative_to_startup").value)
        self.min_position_rad = float(self.get_parameter("min_position_rad").value)
        self.max_position_rad = float(self.get_parameter("max_position_rad").value)

        # --- Validation ---
        if not self.joints:
            raise RuntimeError("Parameter 'joints' is empty.")
        if self.input_mode not in {"imu_axis", "joint_angle_topic", "multi_joint_topics"}:
            raise RuntimeError("Invalid input_mode.")

        # State Variables
        self._base_pos: Optional[List[float]] = None
        self._last_pos: Optional[List[float]] = None
        self._latest_target_pos: Optional[float] = None
        self._target_joint_indices: Dict[str, int] = {}
        self._latest_target_positions: Dict[str, Optional[float]] = {}
        self._imu_zero: Optional[float] = None
        self._server_ready = False
        self._controller_active_ok = False
        self._last_warn_time = {}

        # --- ROS 2 Interfaces ---
        action_prefix = self.controller_ns + "/" if self.controller_ns else ""
        action_name = f"{action_prefix}{self.controller_name}/follow_joint_trajectory"
        self.client = ActionClient(self, FollowJointTrajectory, action_name)

        self._switch_cli = self.create_client(SwitchController, f"{self.controller_manager}/switch_controller")
        self._list_cli = self.create_client(ListControllers, f"{self.controller_manager}/list_controllers")

        # Subscriptions
        self.create_subscription(JointState, self.joint_states_topic, self._on_joint_states, 10)

        if self.input_mode == "imu_axis":
            self.create_subscription(IMUDataArray, self.imu_topic, self._on_imu_data, 20)
            self._target_joint_index = self.joints.index(self.target_joint)
        elif self.input_mode == "joint_angle_topic":
            self.create_subscription(Float64, self.joint_angle_topic, self._on_joint_angle, 20)
            self._target_joint_index = self.joints.index(self.target_joint)
        else: # multi_joint_topics
            for i, topic in enumerate(self.joint_angle_topics):
                joint = self.target_joints[i]
                self._target_joint_indices[joint] = self.joints.index(joint)
                self._latest_target_positions[joint] = None
                self.create_subscription(
                    Float64, 
                    topic, 
                    lambda msg, j=joint, idx=i: self._on_multi_joint_angle(msg, j, idx), 
                    20
                )

        self._timer = self.create_timer(1.0 / self.update_rate, self._tick)
        self.get_logger().info(f"Bridge Active. Mode: {self.input_mode}")

    def _on_joint_states(self, msg: JointState) -> None:
        """Capture the current robot pose."""
        name_to_pos = {name: pos for name, pos in zip(msg.name, msg.position)}
        
        if all(joint in name_to_pos for joint in self.joints):
            current = [name_to_pos[joint] for joint in self.joints]
            self._last_pos = current
            if self._base_pos is None:
                self._base_pos = list(current)
                self.get_logger().info(f"Captured startup pose for {len(self.joints)} joints.")

    def _on_imu_data(self, msg: IMUDataArray) -> None:
        selected = None
        if self.imu_id:
            for imu in msg.imu_data:
                if imu.id == self.imu_id: selected = imu; break
        elif msg.imu_data:
            selected = msg.imu_data[0]

        if selected:
            roll, pitch, yaw = self._quaternion_to_rpy(
                selected.orientation.w, selected.orientation.x,
                selected.orientation.y, selected.orientation.z
            )
            val = {"roll": roll, "pitch": pitch, "yaw": yaw}[self.source_axis]
            
            if self.use_relative_to_startup and self._imu_zero is None:
                self._imu_zero = val
                self.get_logger().info(f"Captured IMU startup zero: {val:.4f}")
            
            if self.use_relative_to_startup and self._imu_zero is not None:
                val -= self._imu_zero
            
            self._latest_target_pos = self._filter(
                self._map(val, self.sign, self.scale, self.offset_rad, self.min_position_rad, self.max_position_rad),
                self._latest_target_pos
            )

    def _on_joint_angle(self, msg: Float64) -> None:
        val = math.radians(msg.data) if self.joint_angle_in_degrees else msg.data
        self._latest_target_pos = self._filter(
            self._map(val, self.sign, self.scale, self.offset_rad, self.min_position_rad, self.max_position_rad),
            self._latest_target_pos
        )

    def _on_multi_joint_angle(self, msg: Float64, joint: str, idx: int) -> None:
        val = math.radians(msg.data) if self.joint_angle_in_degrees else msg.data
        target = self._map(
            val, self.signs[idx], self.scales[idx], self.offset_rads[idx],
            self.min_position_rads[idx], self.max_position_rads[idx]
        )
        self._latest_target_positions[joint] = self._filter(target, self._latest_target_positions[joint])

    def _map(self, val, sign, scale, offset, min_p, max_p) -> float:
        res = sign * scale * val + offset
        return max(min_p, min(max_p, res))

    def _filter(self, target: float, current: Optional[float]) -> float:
        if current is None: return target
        return self.low_pass_alpha * target + (1.0 - self.low_pass_alpha) * current

    def _tick(self) -> None:
        # 1. Ensure controller is active
        if self.activate_on_startup and not self._controller_active_ok:
            self._check_and_activate_controller()
            return

        # 2. Wait for server and joint states
        if not self._server_ready:
            if self.client.wait_for_server(timeout_sec=0.1): self._server_ready = True
            else: return

        if self._last_pos is None:
            self._throttle_warn("wait_js", "Waiting for joint_states...")
            return

        # 3. Prepare positions
        cmd_positions = list(self._last_pos)
        if self.input_mode == "multi_joint_topics":
            if any(v is None for v in self._latest_target_positions.values()):
                self._throttle_warn("wait_multi", "Waiting for all joint topics...")
                return
            for joint, idx in self._target_joint_indices.items():
                cmd_positions[idx] = self._latest_target_positions[joint]
        else:
            if self._latest_target_pos is None:
                self._throttle_warn("wait_single", "Waiting for input data...")
                return
            cmd_positions[self._target_joint_index] = self._latest_target_pos

        self._send_goal(cmd_positions)

    def _send_goal(self, positions: List[float]) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joints
        point = JointTrajectoryPoint()
        point.positions = positions
        
        dur = self.command_duration
        sec = int(dur)
        nanosec = int((dur - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        
        goal.trajectory.points = [point]
        self.client.send_goal_async(goal)

    def _check_and_activate_controller(self) -> None:
        """Simple check if controller is active, if not, try to switch it on."""
        if not self._list_cli.service_is_ready(): return
        
        req = ListControllers.Request()
        future = self._list_cli.call_async(req)
        future.add_done_callback(self._list_callback)

    def _list_callback(self, future):
        try:
            resp = future.result()
            for c in resp.controller:
                if c.name == self.controller_name:
                    if c.state == "active":
                        self._controller_active_ok = True
                        self.get_logger().info(f"Controller '{self.controller_name}' is active.")
                    else:
                        self._request_switch()
                    return
        except Exception as e:
            self.get_logger().error(f"List controllers failed: {e}")

    def _request_switch(self):
        if not self._switch_cli.service_is_ready(): return
        req = SwitchController.Request()
        req.activate_controllers = [self.controller_name]
        req.deactivate_controllers = []
        req.strictness = SwitchController.Request.STRICT
        self._switch_cli.call_async(req)

    @staticmethod
    def _quaternion_to_rpy(w, x, y, z):
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        sinp = 2.0 * (w * y - z * x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def _throttle_warn(self, key, message, interval=2.0):
        now = self.get_clock().now()
        last = self._last_warn_time.get(key)
        if last is None or (now - last).nanoseconds > int(interval * 1e9):
            self.get_logger().warn(message)
            self._last_warn_time[key] = now

def main(args=None):
    rclpy.init(args=args)
    node = ImuJointBridge()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__': main()
