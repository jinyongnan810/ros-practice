# Nav2 (Navigation 2) — ROS 2 Jazzy

Hands-on practice notes for **Nav2 (Navigation 2)** using TurtleBot3 in Gazebo, including official architecture explanations, runtime flow charts, SLAM mapping, and autonomous navigation.

> Official documentation: [Nav2 Documentation](https://docs.nav2.org/) · [Navigation Concepts](https://docs.nav2.org/concepts/index.html) · [REP-105 Coordinate Frames](https://www.ros.org/reps/rep-0105.html)

## Contents

- [Nav2 Architecture Overview](#nav2-architecture-overview)
  - [High-Level Architecture Flowchart](#high-level-architecture-flowchart)
  - [Core Components](#core-components)
  - [Coordinate Frames (REP-105) & Costmaps](#coordinate-frames-rep-105--costmaps)
  - [Lifecycle Management](#lifecycle-management)
- [How Nav2 Runs (Runtime Flow Charts)](#how-nav2-runs-runtime-flow-charts)
  - [End-to-End Navigation Execution](#end-to-end-navigation-execution)
  - [Default Behavior Tree Flow](#default-behavior-tree-flow)
- [Hands-On Practice](#hands-on-practice)
  - [Installation](#installation)
  - [Bringup TurtleBot3](#bringup-turtlebot3)
  - [Making Map (SLAM)](#making-map)
  - [Navigation with the Saved Map](#navigation-with-the-saved-map)

---

## Nav2 Architecture Overview

**Nav2** is the ROS 2 successor to the ROS 1 Navigation Stack. Rather than using a rigid, hardcoded state machine in a single monolithic node, Nav2 is built around four core design ideas from the official documentation:

1. **Managed Lifecycle Nodes:** Every core server implements the ROS 2 lifecycle state machine (`Unconfigured` → `Inactive` → `Active` → `Finalized`), orchestrated by `nav2_lifecycle_manager` for deterministic startup, shutdown, and health monitoring.
2. **Modular Action Servers:** Each navigation responsibility (planning, smoothing, control, recovery behaviors) lives in its own ROS 2 Action Server, allowing asynchronous execution, live feedback, cancellation, and shared costmaps.
3. **Plugin-Based Algorithms (`pluginlib`):** Servers host swappable algorithm plugins configured via YAML (e.g., Smac Planner or NavFn for planning; MPPI, DWB, or Regulated Pure Pursuit for control).
4. **Behavior Tree Orchestration:** `bt_navigator` loads an XML Behavior Tree (`BehaviorTree.CPP`) to decide *what* to run, *when* to replan, and *how* to recover from failures.

### High-Level Architecture Flowchart

```mermaid
flowchart TB
    subgraph External["Inputs & User Interface"]
        RVIZ["RViz / App Client\n(2D Pose Estimate, Nav2 Goal, Waypoints)"]
        MAP_FILE["Saved Map\n(map.yaml / map.pgm)"]
        SENSORS["Sensors\n(/scan, depth, IMU)"]
        ODOM["Odometry\n(/odom)"]
    end

    subgraph Loc["Localization"]
        MAP_SRV["map_server\n(static OccupancyGrid)"]
        AMCL["amcl\n(particle filter pose estimation)"]
    end

    subgraph Orch["High-Level Orchestration"]
        WF["waypoint_follower\n(FollowWaypoints action)"]
        BT["bt_navigator\n(NavigateToPose / NavigateThroughPoses\nBehavior Tree XML)"]
    end

    subgraph Servers["Navigation Task Servers (Action Servers + Plugins)"]
        PLANNER["planner_server\nGlobal Costmap\n(NavFn, Smac, Theta*)"]
        SMOOTHER["smoother_server\n(Simple, Savitzky-Golay,\nConstrained)"]
        CONTROLLER["controller_server\nLocal Costmap\n(DWB, MPPI, RPP)"]
        BEHAVIOR["behavior_server\n(Spin, BackUp, Wait,\nDriveOnHeading)"]
    end

    subgraph Vel["Velocity Conditioning & Safety"]
        VEL_SM["velocity_smoother\n(accel/vel limits)"]
        COL_MON["collision_monitor\n(safety zones & stop/slowdown)"]
        BASE["Robot Base / Gazebo\n(wheel controller)"]
    end

    LM["nav2_lifecycle_manager\n(configure, activate, bond heartbeat)"]

    MAP_FILE --> MAP_SRV
    MAP_SRV -- "/map" --> AMCL
    MAP_SRV -- "/map" --> PLANNER
    SENSORS --> AMCL
    SENSORS --> PLANNER
    SENSORS --> CONTROLLER
    SENSORS --> COL_MON
    ODOM -- "TF: odom -> base_link" --> AMCL
    RVIZ -- "/initialpose" --> AMCL
    AMCL -- "TF: map -> odom" --> PLANNER
    AMCL -- "TF: map -> odom" --> CONTROLLER

    RVIZ -- "FollowWaypoints" --> WF
    WF -- "NavigateToPose" --> BT
    RVIZ -- "NavigateToPose" --> BT

    BT -- "ComputePathToPose" --> PLANNER
    BT -- "SmoothPath (optional)" --> SMOOTHER
    BT -- "FollowPath" --> CONTROLLER
    BT -- "Spin / BackUp / Wait" --> BEHAVIOR

    CONTROLLER -- "cmd_vel_nav" --> VEL_SM
    BEHAVIOR -- "cmd_vel (or cmd_vel_nav)" --> VEL_SM
    VEL_SM -- "cmd_vel_smoothed" --> COL_MON
    COL_MON -- "cmd_vel" --> BASE

    LM -. "Lifecycle transitions\n& bond monitoring" .-> MAP_SRV
    LM -.-> AMCL
    LM -.-> PLANNER
    LM -.-> SMOOTHER
    LM -.-> CONTROLLER
    LM -.-> BEHAVIOR
    LM -.-> BT
    LM -.-> WF
    LM -.-> VEL_SM
    LM -.-> COL_MON
```

> **Note:** In standard `nav2_bringup` setups, `velocity_smoother` sits between the controller and the robot base to enforce kinematic limits, and `collision_monitor` sits right before the final `cmd_vel` output to stop or slow the robot using raw sensor checks. (In ROS 2 Jazzy, `enable_stamped_cmd_vel` allows using `TwistStamped` instead of `Twist`.) Optional servers such as `docking_server` and `route_server` (in newer Nav2 releases) follow the same action-server + plugin pattern.

### Core Components

| Node / Server | Role (Official Nav2 Architecture) | Primary Interface / Examples |
| --- | --- | --- |
| `bt_navigator` | Central coordinator that executes Behavior Tree XML graphs for navigation goals | Actions: `navigate_to_pose`, `navigate_through_poses` |
| `planner_server` | Computes a collision-free global path using the **global costmap** | Action: `compute_path_to_pose`; Plugins: `NavFn`, `SmacPlanner2D/Hybrid/Lattice`, `ThetaStar` |
| `smoother_server` | Refines raw global paths to remove sharp corners and improve kinematic feasibility | Action: `smooth_path`; Plugins: `SimpleSmoother`, `SavitzkyGolaySmoother`, `ConstrainedSmoother` |
| `controller_server` | Tracks the path locally and avoids dynamic obstacles using the **local costmap** | Action: `follow_path`, Topic: `cmd_vel_nav`; Plugins: `DWB`, `MPPI`, `RegulatedPurePursuit` |
| `behavior_server` | Executes recovery and primitive behaviors when navigation stalls or fails | Actions: `spin`, `backup`, `wait`, `drive_on_heading` |
| `waypoint_follower` | Sends an ordered sequence of poses to Nav2 and runs optional task-executor plugins at each stop | Action: `follow_waypoints` |
| `velocity_smoother` | Clamps and interpolates velocity commands to respect velocity, acceleration, and deadband limits | `cmd_vel_nav` → `cmd_vel_smoothed` |
| `collision_monitor` | Final sensor-based safety filter that stops or scales down commands if obstacles enter critical zones | `cmd_vel_smoothed` → `cmd_vel` |
| `map_server` | Loads and serves a saved static occupancy-grid map (`map.yaml` / `map.pgm`) | Topic: `/map` (transient local QoS) |
| `amcl` | Adaptive Monte Carlo Localization using a particle filter to estimate robot pose on the map | Subscribes: `/scan`, `/map`, `/initialpose`; Publishes TF: `map` → `odom` |
| `nav2_lifecycle_manager` | Transitions managed lifecycle nodes through configure/activate/shutdown in order and monitors bond heartbeats | Services: `/<node>/change_state`, `/lifecycle_manager_*/manage_nodes` |

### Coordinate Frames (REP-105) & Costmaps

Nav2 follows ROS standard **REP-105** for its TF2 transform tree:

```mermaid
flowchart LR
    MAP["map\n(world-fixed, drift-free,\nmay jump on correction)"]
    ODOM["odom\n(world-fixed, continuous,\ndrifts over time)"]
    BASE["base_link\n(robot chassis center)"]
    SENSOR["base_scan / sensors\n(LiDAR, camera, IMU)"]

    MAP -- "amcl / SLAM" --> ODOM
    ODOM -- "Wheel / EKF odometry" --> BASE
    BASE -- "robot_state_publisher (URDF)" --> SENSOR
```

To reason about obstacles at different horizons, Nav2 uses **Costmap 2D** grids built from composable layers (static map layer, obstacle/voxel layer, inflation layer, and optional costmap filters such as keep-out zones or speed limits):

| Costmap | Used By | Frame | Typical Scope & Purpose |
| --- | --- | --- | --- |
| `global_costmap` | `planner_server` | `map` | Covers the full known map; combines static map + inflated obstacles for long-term path planning. |
| `local_costmap` | `controller_server` | `odom` | Rolling window centered on the robot; updated rapidly from live sensors for short-term obstacle avoidance. |

### Lifecycle Management

All core Nav2 nodes are ROS 2 **Managed (Lifecycle) Nodes**. `nav2_lifecycle_manager` brings them up sequentially (e.g., map/localization → costmaps/servers → orchestrators) so nodes do not try to use uninitialized maps or TF frames:

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure
    Inactive --> Active: activate
    Active --> Inactive: deactivate
    Inactive --> Unconfigured: cleanup
    Unconfigured --> Finalized: shutdown
    Inactive --> Finalized: shutdown
    Active --> Finalized: shutdown
    Finalized --> [*]
```

---

## How Nav2 Runs (Runtime Flow Charts)

### End-to-End Navigation Execution

When you click **Nav2 Goal** in RViz (or send a `NavigateToPose` action goal from code), the following cycle runs continuously until the robot reaches the goal, gets canceled, or exhausts retries:

```mermaid
sequenceDiagram
    autonumber
    participant User as RViz / Client
    participant BT as bt_navigator
    participant Plan as planner_server
    participant Smooth as smoother_server
    participant Ctrl as controller_server
    participant Vel as velocity_smoother
    participant Col as collision_monitor
    participant Robot as Robot Base / Gazebo
    participant Beh as behavior_server

    User->>BT: NavigateToPose goal
    loop Replan & Control until Goal Reached
        BT->>Plan: ComputePathToPose (global_costmap)
        Plan-->>BT: Global nav_msgs/Path
        opt Path smoothing enabled in BT
            BT->>Smooth: SmoothPath
            Smooth-->>BT: Smoothed Path
        end
        BT->>Ctrl: FollowPath (local_costmap)
        loop High-frequency control loop
            Ctrl->>Vel: cmd_vel_nav
            Vel->>Col: cmd_vel_smoothed
            Col->>Robot: cmd_vel (safety-checked)
            Ctrl-->>BT: Action feedback (progress/distance)
        end
        alt Planner or Controller fails / robot stuck
            BT->>Beh: Clear costmap / Spin / Wait / BackUp
            Beh->>Vel: recovery cmd_vel
            Vel->>Col: cmd_vel_smoothed
            Col->>Robot: cmd_vel
            Beh-->>BT: Recovery result
        end
    end
    BT-->>User: Goal Succeeded (or Aborted if retries exhausted)
```

### Default Behavior Tree Flow

By default, `NavigateToPose` runs a tree structured like `navigate_to_pose_w_replanning_and_recovery.xml`:

```mermaid
flowchart TD
    START(["NavigateToPose Goal Received"]) --> ROOT["RecoveryNode\n(number_of_retries: 6)"]

    ROOT --> PIPE["PipelineSequence\n(tick planning while following)"]
    PIPE --> RATE["RateController\n(e.g. 1 Hz replanning)"]
    RATE --> P_REC["RecoveryNode (retries: 1)\nGlobal Planning"]
    P_REC --> COMP["ComputePathToPose\n(planner_server)"]
    P_REC -. "on failure" .-> CLR_G["ClearEntireCostmap\n(global_costmap)"]

    PIPE --> C_REC["RecoveryNode (retries: 1)\nLocal Control"]
    C_REC --> FOLLOW["FollowPath\n(controller_server)"]
    C_REC -. "on failure" .-> CLR_L["ClearEntireCostmap\n(local_costmap)"]

    COMP -- "valid path" --> FOLLOW
    FOLLOW -- "goal reached" --> DONE(["SUCCESS"])

    ROOT -. "if PipelineSequence fails" .-> SYS_REC["System Recovery Fallback\n(RoundRobin / Sequence)"]
    SYS_REC --> R1["Clear Costmaps\n(local & global)"]
    SYS_REC --> R2["Spin"]
    SYS_REC --> R3["Wait"]
    SYS_REC --> R4["BackUp"]
    R1 & R2 & R3 & R4 --> RETRY{"Retries left?"}
    RETRY -- "Yes" --> PIPE
    RETRY -- "No" --> FAIL(["ABORTED"])
```

- **`PipelineSequence`** keeps feeding updated global paths from the `RateController` (`~1 Hz`) into `FollowPath` without halting the controller every time a new path is requested.
- **`RecoveryNode`** catches failures locally first (clearing the relevant costmap and retrying once) before escalating to the top-level fallback actions (`Spin`, `Wait`, `BackUp`) up to 6 times.

---

## Hands-On Practice

### Installation
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

### Bringup TurtleBot3
```bash
# Start turtle bot
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Control the bot
export TURTLEBOT3_MODEL=waffle
sudo apt install ros-jazzy-turtlebot3-teleop
ros2 run turtlebot3_teleop teleop_keyboard

# Show lidar
`...`button -> Visualize lidar -> scan


```

### Making Map
```bash
# Install necessary packages
sudo apt install ros-jazzy-turtlebot3-cartographer

# Launch bot
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Launch SLAM
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True

# Control the bot to explore the environment
export TURTLEBOT3_MODEL=waffle
ros2 run turtlebot3_teleop teleop_keyboard

# Save the map
ros2 run nav2_map_server map_saver_cli -f ./map
```

### Navigation with the Saved Map

```bash
# Install dds
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
sudo apt install ros-jazzy-turtlebot3-navigation2

# Start the robot 
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Launch navigation with the saved map
ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=./map/map.yaml use_sim_time:=True

# Tap(for position) and long tap (for orientation) 2D Pose Estimate in RViz to set the initial pose of the robot

# Start navigation by tapping Nav2 Goal in RViz
# For multiple goals, use Start Waypoint Following in RViz and tap Nav2 Goal multiple times to set them, then tap start.
```