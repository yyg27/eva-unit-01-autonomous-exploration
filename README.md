# EVA-UNIT-01  
## FSM-Based Autonomous Exploration System with ROS & Gazebo Simulation

**Demo Link:** [EVA-UNIT-01 DEMO](https://youtu.be/B3kIkYV0qb4)  

## 1. Introduction

This project implements an **FSM (Finite State Machine) based autonomous exploration system** for a mobile robot (TurtleBot Burger) in the Gazebo simulation environment.  
The robot uses **LIDAR sensor data** to detect obstacles and make real-time navigation decisions.

The main objective is to enable the robot to:
- Move autonomously in an unknown environment
- Avoid obstacles safely
- Recover from stuck situations
- Perform limited random exploration to prevent deadlocks

---

## 2. System Architecture

The system is built on **ROS (Robot Operating System)** on **Ubuntu 20.04 LTS** and follows a modular publisher–subscriber architecture.

### ROS Topics Used

- **`/scan`** (`sensor_msgs/LaserScan`)  
  Provides distance measurements from the LIDAR sensor.

- **`/cmd_vel`** (`geometry_msgs/Twist`)  
  Used to control the robot’s linear and angular velocities.

- **Gazebo Simulator**  
  Provides the physics-based simulation environment.

---

## 3. Project Directory Structure
To maintain a modular ROS structure, the project is organized as follows:
```bash
eva_unit_01/
├── launch/
│   └── magi_system.launch      # Main launch file for simulation, SLAM, and controller
├── scripts/
│   └── eva_auto_explorer.py    # Primary Python script for FSM-based navigation
├── urdf/
│   └── eva_unit_01.urdf.xacro  # Customized URDF/Xacro model with EVA-01 theme
├── CMakeLists.txt              # Build system configuration
└── package.xml                 # Package metadata and ROS dependencies
```

---
## 4. LIDAR Sectoring and Perception
To interpret environmental data, the raw 360-point LIDAR array (n=360) is partitioned into strategic sectors relative to the robot's front-facing center (0°):

| Sector | Index Range | Purpose |
| :--- | :--- | :--- |
| **Front** | [0, 20] & [340, 360] | Main path clearance detection |
| **Left** | [20, 100] | Side obstacle detection (Left) |
| **Right** | [260, 340] | Side obstacle detection (Right) |

## 5. Finite State Machine (FSM) Design

The robot’s behavior is modeled using a **Finite State Machine (FSM)** to ensure deterministic and readable decision logic.

FSM helps to:
- Separate behaviors clearly
- Prevent unstable oscillations
- Simplify debugging and tuning
- Improve robustness in dynamic environments

---

## 6. FSM States Description

### 6.1 FORWARD
- Default exploration state
- Robot moves straight with constant linear velocity
- Continuously monitors obstacle distances

### 6.2 AVOID_LEFT
- Activated when an obstacle is detected in front
- Left side has more free space than right
- Robot moves forward slowly while turning left

### 6.3 AVOID_RIGHT
- Activated when an obstacle is detected in front
- Right side has more free space than left
- Robot moves forward slowly while turning right

### 6.4 BACKUP
- Emergency recovery state
- Triggered when an obstacle is extremely close
- Robot moves backward and rotates randomly
- Prevents permanent wall collision

### 6.5 RANDOM_TURN
- Activated with a low probability during forward motion
- Introduces randomness to avoid cyclic paths
- Robot rotates in place for a short duration

---

## 7. State Transition Logic

The FSM transitions are based on LIDAR distance thresholds and timers.

### Key Conditions
- **Front distance < 0.35 m** → BACKUP
- **Front distance < 0.5 m** → AVOID_LEFT or AVOID_RIGHT
- **Random probability (0.005)** → RANDOM_TURN
- **Timer expiration** → Return to FORWARD

---

## 8. FSM State Diagram

```mermaid
 stateDiagram-v2
    [*] --> FORWARD : Mission Start

    FORWARD --> BACKUP : Front < 0.35 m
    FORWARD --> AVOID_LEFT : Front < 0.5 m & Left > Right
    FORWARD --> AVOID_RIGHT : Front < 0.5 m & Right > Left
    FORWARD --> RANDOM_TURN : Random Probability (0.005)

    BACKUP --> FORWARD : Timer Expired
    AVOID_LEFT --> FORWARD : Timer Expired
    AVOID_RIGHT --> FORWARD : Timer Expired
    RANDOM_TURN --> FORWARD : Timer Expired

    FORWARD --> [*] : System Shutdown
```


---

## 9. Challenges and Troubleshooting
* **LIDAR Index Normalization:** Initial failures in obstacle detection were traced to incorrect index mapping. This was resolved by normalizing sectors around the 0° center.
* **XML Parsing Errors:** Encountered "junk after document element" and "no element found" errors due to duplicate tags. Resolved by auditing the XML hierarchy and ensuring a single `<robot>` root element. But this was eventually scrapped 
*  **URDF Error:** Could not find a way to customize robot's colors and spawn it functionally. SEE **10. Model Customization (URDF)** Section
* **Node Conflict:** Resolved `/rviz` naming conflicts in the launch file by optimizing `turtlebot3_slam.launch` arguments to prevent duplicate visualizer instances.

* **Deadlock in Concave Corners:** The robot frequently entered "deadlock" loops when facing concave corners where the LIDAR detected obstacles on both sides simultaneously. This was resolved by implementing the `BACKUP` state as a high-priority global interrupt. By forcing the robot to reverse and execute a random-degree turn, it successfully escaped local minima and resumed exploration.

---
## 10. Model Customization (URDF)
The robot's visual identity was customized in the URDF (Xacro) file to reflect the **EVA-UNIT-01** concept:
* **Base Link:** Purple
* **Wheels:** Green
* **LIDAR Scanner:** Orange

This was achieved by modifying the `<gazebo reference="...">` tags and material properties within the `eva_unit_01.urdf.xacro` file. BUT this was scraped because of **turtlebot3_world.launch**'s robot spawning system was to complicated for me to bypass and when I managed to bypass, the  newly spawned robot would tip over and fall onto its side.


---
## 11. Conclusion
**EVA-UNIT-01** successfully demonstrated autonomous navigation in unknown terrains. The integration of a reactive FSM with Gmapping SLAM allowed the robot to generate maps while effectively avoiding obstacles.

---

## 12. Setup & Run Instructions

To deploy the **EVA-UNIT-01** system on your local machine, follow these steps:

### 1. Clone the Repository
Navigate to your catkin workspace's `src` folder and clone the project:

```bash
cd ~/catkin_ws/src
git clone https://github.com/cen449/25-project-i-yyg27.git
```
### 2. Build the Workspace
Return to the workspace root and build the packages:
```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 3. Set Execution Permissions
Ensure the autonomous explorer script is executable:
```bash
chmod +x ~/catkin_ws/src/eva_unit_01/scripts/eva_auto_explorer.py
```

### 4. Launch the System
Run the entire stack (Gazebo, SLAM, and Controller) with a single command:
```bash
# Set the TurtleBot3 model first
export TURTLEBOT3_MODEL=burger

# Launch the mission
roslaunch eva_unit_01 magi_system.launch
```

