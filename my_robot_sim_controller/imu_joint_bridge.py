#!/usr/bin/env python3
import math
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from imu_msgs.msg import IMUDataArray
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

class SingleImuJointBridge(Node):
    def __init__(self):
        super().__init__("imu_joint_bridge")

        # Declare parameters
        self.declare_parameter("controller_ns", "/my_robot_sim")
        self.declare_parameter("controller_name", "robot_effort_pid_controller")
        self.declare_parameter("controller_manager", "/my_robot_sim/controller_manager")
        self.declare_parameter("joint_states_topic", "/my_robot_sim/joint_states")
        
        self.declare_parameter("target_joint", "ankle_joint")
        self.declare_parameter("command_duration", 0.12)
        self.declare_parameter("update_rate", 100.0)
        self.declare_parameter("activate_on_startup", True)
        self.declare_parameter("switch_timeout", 1.0)

        self.declare_parameter("imu_topic", "/xsens_imu_data")
        self.declare_parameter("imu_id", "")
        self.declare_parameter("source_axis", "pitch")
        
        self.declare_parameter("sign", 1.0)
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("offset_rad", 0.0)
        self.declare_parameter("use_relative_to_startup", True)
        self.declare_parameter("min_position_rad", -0.52)
        self.declare_parameter("max_position_rad", 0.52)
        self.declare_parameter("low_pass_alpha", 0.15)

        # Retrieve parameters
        self.controller_ns = self.get_parameter("controller_ns").value.rstrip("/")
        self.controller_name = self.get_parameter("controller_name").value
        self.controller_manager = self.get_parameter("controller_manager").value.rstrip("/")
        self.joint_states_topic = self.get_parameter("joint_states_topic").value
        self.target_joint = self.get_parameter("target_joint").value
        self.command_duration = self.get_parameter("command_duration").value
        self.update_rate = self.get_parameter("update_rate").value
        self.activate_on_startup = self.get_parameter("activate_on_startup").value
        self.switch_timeout = self.get_parameter("switch_timeout").value

        self.imu_topic = self.get_parameter("imu_topic").value
        self.imu_id = self.get_parameter("imu_id").value
        self.source_axis = self.get_parameter("source_axis").value.lower()

        self.sign = self.get_parameter("sign").value
        self.scale = self.get_parameter("scale").value
        self.offset_rad = self.get_parameter("offset_rad").value
        self.use_relative_to_startup = self.get_parameter("use_relative_to_startup").value
        self.min_position_rad = self.get_parameter("min_position_rad").value
        self.max_position_rad = self.get_parameter("max_position_rad").value
        self.low_pass_alpha = self.get_parameter("low_pass_alpha").value

        # Validation
        if self.source_axis not in {"roll", "pitch", "yaw"}:
            raise RuntimeError("source_axis must be one of: roll, pitch, yaw.")

        # State Variables
        self._latest_target_pos: Optional[float] = None
        self._imu_zero: Optional[float] = None
        self._last_warn_time = {}
        self._server_ready = False

        # ROS 2 Interfaces
        action_name = f"{self.controller_ns}/{self.controller_name}/follow_joint_trajectory"
        self.client = ActionClient(self, FollowJointTrajectory, action_name)
        
        self.create_subscription(IMUDataArray, self.imu_topic, self._on_imu_data, 20)
        self._timer = self.create_timer(1.0 / self.update_rate, self._tick)

        self.get_logger().info(f"Bridge Active. Mapping IMU {self.source_axis} -> {self.target_joint}")

    def _on_imu_data(self, msg: IMUDataArray) -> None:
        selected = None
        if self.imu_id:
            for imu in msg.imu_data:
                if imu.id == self.imu_id:
                    selected = imu
                    break
        elif msg.imu_data:
            selected = msg.imu_data[0] # Grab first if no ID specified

        if selected is None:
            self._throttle_warn("missing_imu", f"Waiting for IMU data on {self.imu_topic}...")
            return

        # Convert Quaternion to Euler
        roll, pitch, yaw = self._quaternion_to_rpy(
            selected.orientation.w,
            selected.orientation.x,
            selected.orientation.y,
            selected.orientation.z,
        )
        
        source_value = {"roll": roll, "pitch": pitch, "yaw": yaw}[self.source_axis]

        # Handle Startup Zeroing
        if self.use_relative_to_startup and self._imu_zero is None:
            self._imu_zero = source_value
            self.get_logger().info(f"Captured startup {self.source_axis} zero: {self._imu_zero:.4f} rad")

        if self.use_relative_to_startup and self._imu_zero is not None:
            source_value -= self._imu_zero

        # Apply limits and mapping
        target = self.sign * self.scale * source_value + self.offset_rad
        target = max(self.min_position_rad, min(self.max_position_rad, target))

        # Low-pass filter
        if self._latest_target_pos is None:
            self._latest_target_pos = target
        else:
            alpha = self.low_pass_alpha
            self._latest_target_pos = alpha * target + (1.0 - alpha) * self._latest_target_pos

    def _tick(self) -> None:
        if not self._server_ready:
            if self.client.wait_for_server(timeout_sec=0.1):
                self._server_ready = True
            else:
                self._throttle_warn("action_server", "Waiting for controller action server...")
                return

        if self._latest_target_pos is None:
            return # Waiting for first IMU sample

        # Send command to Gazebo
        self._send_goal_position(self._latest_target_pos, self.command_duration)

    def _send_goal_position(self, target_pos: float, move_time: float) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self.target_joint]

        point = JointTrajectoryPoint()
        point.positions = [target_pos]
        
        sec = int(move_time)
        nanosec = int((move_time - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)

        goal.trajectory.points = [point]
        self.client.send_goal_async(goal)

    @staticmethod
    def _quaternion_to_rpy(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    def _throttle_warn(self, key: str, message: str, interval_sec: float = 2.0) -> None:
        now = self.get_clock().now()
        last = self._last_warn_time.get(key)
        if last is None or (now - last).nanoseconds > int(interval_sec * 1e9):
            self.get_logger().warn(message)
            self._last_warn_time[key] = now

def main() -> None:
    rclpy.init()
    node = SingleImuJointBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()