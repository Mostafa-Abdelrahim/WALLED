# **WALLED \- ROS 2 Simulation Platform**

A fully integrated ROS 2 simulation for the **WALLED** robot. This package provides a physics-accurate Gazebo Harmonic simulation featuring a differential drive base, dual 4-DOF robotic arms (EEZYbotARM mk2), and a first-person camera sensor for AI and Navigation testing.

![WALLED](imgs/Screenshot%202026-06-29%20193432.png)

## **🛠️ System Requirements**

This package is built for the modern ROS 2 stack. Your system must have:

* **OS:** Ubuntu 24.04 (Native or WSL2)  
* **ROS 2:** Jazzy Jalisco  
* **Simulator:** Gazebo Harmonic

### **Required Dependencies**

Before running the simulation, ensure you have the required ROS 2 bridges and controllers installed:
```bash
sudo apt update  
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control ros-jazzy-ros-gz-bridge ros-jazzy-xacro ros-jazzy-robot-state-publisher
```
## **🚀 Installation & Setup**

1. **Clone the repository** into your ROS 2 workspace: 
   ```bash
   mkdir \-p \~/ros2\_ws/src  
   cd \~/ros2\_ws/src  
   git clone \<YOUR\_GITHUB\_REPO\_URL\_HERE\> WALLED
   ```

2. **⚠️ CRITICAL: Fix Absolute Paths for Your PC** To ensure stability, the URDF currently uses absolute file paths. You must update the paths to match your Ubuntu username. Run this command inside the WALLED folder, replacing YOUR\_USERNAME with your actual Linux username:  
   ```bash
   cd \~/ros2\_ws/src/WALLED  
   find . \-type f \\( \-name "\*.urdf" \-o \-name "\*.py" \-o \-name "\*.yaml" \\) \-exec sed \-i 's|/home/mos24|/home/YOUR\_USERNAME|g' {} \+
   ```

3. **Build the workspace:**  
   ```bash
   cd \~/ros2\_ws  
   colcon build \--packages-select WALLED  
   source install/setup.bash
   ```
## **🎮 Running the Simulation**

Boot the physics engine, spawn the robot, bridge the sensors, and start the motor controllers with a single command:
```bash
ros2 launch WALLED bringup.launch.py
```
*(Alternatively, you can run ros2 launch src/WALLED/launch/bringup.launch.py directly from the workspace root).*

## **🧠 API Handoff (For AI & Navigation Teams)**

Once the launch file is running, the robot exposes the following ROS 2 topics for your algorithms:

### **⏱️ Clock (Crucial)**

* **Topic:** /clock  
* **Type:** rosgraph\_msgs/msg/Clock  
* **Note:** Ensure your AI nodes are launched with the use\_sim\_time:=true parameter so they synchronize with the Gazebo physics engine.

### **🚗 Base Navigation (Diff Drive)**

* **Topic:** /cmd\_vel  
* **Type:** geometry\_msgs/msg/Twist  
* **Usage:** Publish linear x and angular z velocities here to drive the robot.

### **👁️ Vision (Camera)**

* **Topic:** /camera/image\_raw  
* **Type:** sensor\_msgs/msg/Image  
* **Details:** 640x480 RGB camera mounted inside the left eye of the robot. 30 FPS.

### **🦾 Arm Control (ros2\_control)**

The arms are managed by JointTrajectoryController. You can send planned paths (e.g., from MoveIt 2\) to:

* **Left Arm:** /left\_arm\_controller/joint\_trajectory  
* **Right Arm:** /right\_arm\_controller/joint\_trajectory  
* **Joint States:** Subscribe to /joint\_states to read the current angle of all 10 arm joints.