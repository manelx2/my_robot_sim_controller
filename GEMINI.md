🚀 Technical Retrospective: Resolving ROS2 Launch Loops & Node Duplication
📌 Executive Summary

During the integration of the my_robot_sim_controller, the system experienced infinite launch recursion and node duplication. The root cause was identified as a non-linear (cyclic) launch architecture where high-level system launches were being treated as re-usable components.

By refactoring the launch logic into a Directed Acyclic Graph (DAG), we eliminated node conflicts and restored system stability.
🧠 The Problem: "The Inclusion Trap"

In ROS2, IncludeLaunchDescription is powerful but dangerous. When a launch file is designed to be both a standalone orchestrator and a reusable module, it inevitably leads to redundancy.
❌ The "Spaghetti" Inclusion Pattern

The diagram below illustrates how the system was unintentionally structured:

    imu_bridge.launch.py acted as a "God File," including the driver and the bridge.

    joint_angle_demo.launch.py included the "God File" plus its own dependencies.

    Result: The XSens driver was being commanded to start 2-3 times, causing resource contention and PID collisions.

🔍 Diagnostic Symptoms

If you encounter these behaviors in the future, the launch architecture is likely the culprit:
Symptom	Observation
Node Duplication	ros2 node list shows multiple instances of the same name (e.g., /imu_bridge).
Log Spam	Console output repeats initialization messages in a tight loop.
Resource Shifting	Drivers fail to open serial ports because a "ghost" instance of the same node already has it locked.
Jitter	Controllers experience 2x or 3x the expected latency due to CPU saturation from redundant nodes.
🛠️ The Solution: Modular Refactoring

We moved from a Nested Hierarchy to a Flat Component model.
1. The "Leaf Node" Rule

Every subsystem (XSens, IMU Bridge, Controller) now has a "Leaf" launch file. These files only launch their respective nodes. They do not include other launch files.
2. The Single Entry Point

We implemented a main.launch.py (or robot_bringup.launch.py) that acts as the single source of truth.
✅ Refactored Architecture Example

imu_bridge.launch.py (The Component):
Python

# Clean and simple: No includes!
def generate_launch_description():
    return LaunchDescription([
        Node(
            package="my_robot_sim_controller",
            executable="imu_bridge_node",
            name="imu_bridge"
        )
    ])

main.launch.py (The Orchestrator):
Python

# The only place where merging happens
def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription("xsens_driver.launch.py"),
        IncludeLaunchDescription("imu_bridge.launch.py"),
        IncludeLaunchDescription("robot_state_publisher.launch.py"),
    ])

🧪 Verification Protocol

To ensure the fix is active, run the following sequence:

    Launch the system: ros2 launch my_robot_sim_controller main.launch.py

    Audit the Graph: ros2 node list — Verify exactly one instance of each node exists.

    Trace the Logic: ros2 launch my_robot_sim_controller main.launch.py --print

    This outputs the entire expanded launch tree so you can spot hidden recursions.
