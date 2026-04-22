# My Robot Sim Controller: IMU-to-Gazebo Bridge

This package provides a high-performance bridge between XSens IMU data and ROS 2 Joint Trajectory Controllers (Gazebo/Hardware). It has been upgraded to match the **H3 Exoskeleton Demo Standard (2026-03-15)**.

## 🛠️ Key Improvements (Today's Update)

1.  **DAG Launch Architecture**: Resolved infinite launch recursion and node duplication by implementing a Directed Acyclic Graph (DAG) model. The bridge is now a "Leaf Node," and orchestration is handled by dedicated launchers.
2.  **H3 Reference Architecture**:
    *   **Multi-Joint Support**: Capability to drive multiple joints (Hip, Knee, Ankle) simultaneously using `multi_joint_topics`.
    *   **Controller Management**: Automatic detection and activation of the `robot_effort_pid_controller` via the `controller_manager`.
    *   **Startup Pose Capture**: Subscribes to `/my_robot_sim/joint_states` on startup to ensure a smooth transition from the robot's current pose.
3.  **Kinematic Integration**: Native support for the `xsens_mtw_ankle_angle` node, which uses the `matlab_zxz_diff` method for biomechanically accurate joint angle estimation.
4.  **Source-First Workflow**: "Terminal 3" launcher points directly to `src/` configuration files, allowing real-time tuning without the need for a `colcon build` after every YAML change.

---

## 🚀 Recommended Workflow (3-Terminal Setup)

### Terminal 1: IMU Hardware Driver
Connect the XSens AW-DA2 station and start the manager.
```bash
ros2 run xsens_mtw_driver xsens_mtw_manager
```

### Terminal 2: Gazebo Simulation
Launch the robot simulation and the ROS 2 Control controllers.
```bash
ros2 launch my_robot gazebo_xacro.launch.py
```

### Terminal 3: Kinematics + Bridge (The "Brain")
Launch the angle calculation node and the robot bridge together.
```bash
ros2 launch my_robot_sim_controller imu_bridge.launch.py
```
*Note: This launcher defaults to the standard XSens IMU IDs for the right ankle (Shank: 00B4F09E, Foot: 00B4F0A0).*

---

## 🔢 Input Modes

Configurable in `config/imu_bridge_params.yaml` under the `input_mode` parameter:

| Mode | Input Source | Use Case |
| :--- | :--- | :--- |
| **`multi_joint_topics`** | Multiple `Float64` topics | **Production.** Full H3-style kinematics (Hip/Knee/Ankle). |
| **`joint_angle_topic`** | Single `Float64` topic | **Testing.** Focus on a single pre-calculated joint angle. |
| **`imu_axis`** | Raw `IMUDataArray` | **Surgical.** Map one physical IMU directly to a joint. |

---

## ⚙️ Configuration Schema

The system is currently optimized for:
- **Namespace**: `/my_robot_sim`
- **Controller**: `robot_effort_pid_controller`
- **Target Joint**: `ankle_joint`
- **Input Axis**: `pitch` (from XSens)

**Mapping Logic**: 
$$\theta_{robot} = \text{clamp}(\text{sign} \cdot \text{scale} \cdot \theta_{human} + \text{offset}, \theta_{min}, \theta_{max})$$

---

## 🚦 Troubleshooting

1.  **"Waiting for input data..."**: The `xsens_mtw_ankle_angle` node (started in Terminal 3) requires **all 7 IMUs** (Trunk, Thighs, Shanks, Feet) to be active. If one is missing, it will not publish angles.
2.  **Robot Not Moving**: Verify the controller state:
    ```bash
    ros2 control list_controllers -n /my_robot_sim
    ```
3.  **Recursive Launch Errors**: The launch system has been refactored into a Directed Acyclic Graph (DAG) to prevent circular references. Always use `imu_bridge.launch.py`.

---

*For detailed architectural notes on why these changes were made, please refer to [GEMINI.md](./GEMINI.md).*
