# 🦾 PROMETHEUS ARM — 6-DOF Industrial Robotics Reference Architecture

**Industrial Reference Architecture: MoveIt 1 Motion Planning, Analytical IKFast, Gazebo 11 Physics, and Active Safety Interlocks**

[![ROS Noetic](https://img.shields.io/badge/ROS-Noetic%20(Ubuntu%2020.04)-brightgreen.svg?logo=ros&logoColor=white)](https://wiki.ros.org/noetic)
[![MoveIt 1](https://img.shields.io/badge/Motion%20Planning-MoveIt%201.1-1B4F72.svg)](https://moveit.ros.org/)
[![Gazebo 11](https://img.shields.io/badge/Simulation-Gazebo%2011-orange.svg?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Kinematics: IKFast](https://img.shields.io/badge/Kinematics-IKFast%20Analytical-purple.svg)](https://github.com/sam-black007/prometheus-arm)
[![CI Build](https://github.com/sam-black007/prometheus-arm/actions/workflows/ros1-ci.yml/badge.svg)](https://github.com/sam-black007/prometheus-arm/actions/workflows/ros1-ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Last Commit](https://img.shields.io/github/last-commit/sam-black007/prometheus-arm.svg)](https://github.com/sam-black007/prometheus-arm/commits/main)
[![Commit Activity](https://img.shields.io/github/commit-activity/m/sam-black007/prometheus-arm.svg)](https://github.com/sam-black007/prometheus-arm/graphs/commit-activity)

---

## 📊 KPI Strip

| Metric | Value |
|--------|-------|
| **DOF** | 6 revolute + 1 prismatic (gripper) |
| **IK Solver** | Analytical IKFast (closed-form, <5 ms) |
| **ROS Distro** | Noetic Ninjemys (Ubuntu 20.04) |
| **MoveIt** | 1.1 |
| **Simulation** | Gazebo 11 + `ros_control` |
| **Gripper** | Robotiq 2F-140 adaptive parallel-jaw |
| **Safety** | Latched `/emergency_stop` + 0.05 rad margin watchdog |
| **Control Rate** | 50 Hz `PositionJointInterface` |

---

## 📑 Contents

- [Key Features](#-key-features)
- [System Architecture](#-system-architecture)
- [Visuals](#-visuals)
- [Quick Start](#-quick-start)
- [Workspace & Packages](#-workspace--packages)
- [What's in the Bundle](#-whats-in-the-bundle)
- [FAQ](#-faq)
- [Roadmap (Planned — Not Shipped)](#-roadmap-planned---not-shipped)
- [Contributors](#-contributors)
- [License](#-license)

---

## ✨ Key Features

- **6-DOF Kinematic Chain with Prismatic Gripper** — High-precision URDF/Xacro with collision geometry, realistic inertias, and Robotiq 2F-140 continuous trajectory action control.
- **Analytical IKFast Solver Plugin** — Sub-millisecond closed-form IK (`owr_gripper_arm_manipulator_kinematics/IKFastKinematicsPlugin`), 0.005 rad search resolution, 5 ms timeout. Eliminates local minima and seed sensitivity of numerical solvers.
- **Multi-Pipeline Motion Planning** — Runtime switching between Pilz Industrial (deterministic `PTP`, `LIN`, `CIRC`), OMPL (`RRTConnect`, `RRT*`, `PRM*`), CHOMP, and STOMP.
- **Real-Time 3D Perception & OctoMap** — Simulated RGB-D → PCL voxel grid (1 cm leaf) → OctoMap (5 cm voxels) → MoveIt PlanningSceneMonitor for dynamic collision avoidance.
- **Strict `ros_control` PID Tuning** — Dual `JointTrajectoryController` (arm + gripper) at 50 Hz with feedforward/feedback gains under `PositionJointInterface`.
- **Active Safety Watchdog & Latched E-Stop** — Independent Python daemon (`safety_node.py` @ 10 Hz) validating joint positions against URDF bounds with 0.05 rad safety envelope; bi-directional latched `/emergency_stop` topic.
- **Automated CI/CD** — GitHub Actions compiling the full workspace on Ubuntu 20.04 against ROS Noetic Desktop Full.

---

## 🏗 System Architecture

```mermaid
flowchart TD
    subgraph UserLayer["User / GUI Layer"]
        RVIZ["RViz / MoveIt Rviz Plugin<br/>(Goal Pose, Planning Request)"]
        CLI["CLI / Scripts<br/>(PickNPlace, ArmMotion)"]
    end

    subgraph MoveItCore["MoveIt 1.1 Motion Planning"]
        MG["move_group Node<br/>Planning Scene Monitor"]
        IK["IKFast 6-DOF Plugin<br/>(Closed-Form Analytical IK)"]
        PLANNERS["Planning Pipelines:<br/>• Pilz Industrial (LIN, PTP, CIRC)<br/>• OMPL (RRT*, PRM*)<br/>• CHOMP / STOMP"]
        MG --- IK
        MG --- PLANNERS
    end

    subgraph Execution["Trajectory Execution"]
        TRAJ_EXEC["FollowJointTrajectory Action Server<br/>(/arm_manipulator_controller)"]
        ARM_CTRL["arm_manipulator_controller<br/>(PositionJointInterface @ 50 Hz)"]
        GRIP_CTRL["gripper_trajectory_controller<br/>(PositionJointInterface @ 50 Hz)"]
        TRAJ_EXEC --> ARM_CTRL & GRIP_CTRL
    end

    subgraph Plant["Simulation / Hardware Plant"]
        GAZEBO["Gazebo 11 Physics<br/>(gazebo_ros_control plugin)"]
        HARDWARE["Real Hardware Interface<br/>(Arduino Mega 2560 + RAMPS 1.4)"]
        ARM_CTRL & GRIP_CTRL --> GAZEBO
        ARM_CTRL & GRIP_CTRL -.-> HARDWARE
    end

    subgraph Safety["Safety Interlock Layer"]
        SN["safety_node.py<br/>(Watchdog @ 10 Hz)"]
        ESTOP[("/emergency_stop<br/>Latched Bool Topic)"]
        SN -->|Publishes| ESTOP
        ESTOP -->|Cancels Goals| TRAJ_EXEC
        ESTOP -.->|Cuts Power| HARDWARE
    end

    subgraph Feedback["State Feedback"]
        JSC["joint_state_controller<br/>(/joint_states @ 50 Hz)"]
        RSP["robot_state_publisher<br/>(TF Tree Broadcast)"]
        GAZEBO --> JSC
        HARDWARE -.-> JSC
        JSC --> MG
        JSC --> SN
        JSC --> RSP
    end

    RVIZ -->|Plan & Execute| MG
    CLI -->|Plan & Execute| MG
    MG -->|Trajectory| TRAJ_EXEC
```

---

## 🖼 Visuals

All diagrams are pre-generated in [`docs/assets/`](docs/assets/).

| Asset | Description |
|-------|-------------|
| [`architecture.png`](docs/assets/architecture.png) | Full system architecture: user/GUI → MoveIt planning → IKFast → trajectory execution → Gazebo/real with safety interlock (`/emergency_stop`). 1100×520. |
| [`spec-chart.png`](docs/assets/spec-chart.png) | Kinematic specification chart: 6 revolute joints (BJ, SJ, EJ, W1J, W2J, W3J) + prismatic finger_joint with limits, masses, and reach (~560 mm). 920×420. |
| [`social-preview.png`](docs/assets/social-preview.png) | Repository social card for GitHub/Open Graph. 1280×640. |

<p align="center">
  <img src="docs/assets/architecture.png" alt="System Architecture Overview" width="850"><br>
  <em>Figure 1 — End-to-end architecture with safety interlock</em>
</p>

<p align="center">
  <img src="docs/assets/spec-chart.png" alt="Kinematic Specification Chart" width="720"><br>
  <em>Figure 2 — Joint limits, link masses, and reach envelope</em>
</p>

<p align="center">
  <img src="docs/assets/social-preview.png" alt="Social Preview Card" width="640"><br>
  <em>Figure 3 — Repository social card</em>
</p>

---

## 🚀 Quick Start

> **Prerequisites:** Ubuntu 20.04 LTS, ROS Noetic Desktop Full, `catkin_tools` or `catkin_make`.

```bash
# 1. Install build dependencies
sudo apt update
sudo apt install -y python3-rosdep python3-catkin-tools git

# 2. Initialize rosdep (once per machine)
sudo rosdep init
rosdep update

# 3. Create workspace & clone
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/sam-black007/prometheus-arm.git 6dof

# 4. Resolve & install package dependencies
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y

# 5. Build (Release profile)
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### Launch the Hardened Workcell (4 terminals)

```bash
# Terminal 1 — Gazebo physics + robot spawn
source ~/catkin_ws/devel/setup.bash
roslaunch owr_gazebo robot_6dof_gazebo_spawn.launch gui:=true

# Terminal 2 — MoveIt planning + RViz
source ~/catkin_ws/devel/setup.bash
roslaunch owr_moveit_config robot_6dof_moveit_sim.launch

# Terminal 3 — Safety watchdog (required for E-Stop)
source ~/catkin_ws/devel/setup.bash
rosrun owr_manipulation safety_node.py

# Terminal 4 — Run a demo
source ~/catkin_ws/devel/setup.bash
# Basic motion smoke test:
rosrun owr_manipulation ArmMotion
# Autonomous 8-stage pick-and-place:
rosrun owr_manipulation PickNPlace
```

### Verify the Workcell

```bash
# Controller status
rosservice call /controller_manager/list_controllers

# Joint state frequency (~50 Hz expected)
rostopic hz /joint_states

# Emergency stop state (should be false)
rostopic echo /emergency_stop -n 1
```

---

## 📦 Workspace & Packages

```
prometheus-arm/
├── owr_description/                              # URDF, Xacro, visual/collision STLs, transmissions
├── owr_gazebo/                                   # Gazebo worlds, spawn, PID controllers (50 Hz)
├── owr_moveit_config/                            # SRDF, joint limits, kinematics.yaml, multi-pipeline launch
├── owr_manipulation/                             # C++ motion nodes (PickNPlace, ArmMotion) + safety_node.py
├── owr_gripper_ikfast_arm_manipulator_plugin/    # OpenRAVE IKFast analytical solver plugin for MoveIt
├── docs/                                         # Technical reference, industrial hardening checklist
│   └── assets/                                   # Pre-generated PNGs (architecture, spec-chart, social-preview)
└── images/                                       # Legacy diagrams (referenced by docs/)
```

| Package | Role | Key Files |
|---------|------|-----------|
| `owr_description` | Kinematic models, meshes, transmissions | `urdf/owr.urdf.xacro`, `launch/owr_description.launch` |
| `owr_gazebo` | Physics worlds, spawn, PID gains | `config/controllers.yaml`, `worlds/pick_place.world` |
| `owr_moveit_config` | MoveIt 1.1 config, SRDF, pipelines | `config/kinematics.yaml`, `launch/move_group.launch` |
| `owr_manipulation` | C++ orchestration + Python safety | `src/PickNPlace.cpp`, `src/ArmMotion.cpp`, `safety_node.py` |
| `owr_gripper_ikfast_arm_manipulator_plugin` | Analytical IKFast plugin | `src/owr_gripper_arm_manipulator_ikfast_moveit_plugin.cpp` |

---

## 📦 What's in the Bundle

- **Complete ROS 1 Noetic catkin workspace** — 5 packages, builds clean with `catkin_make`.
- **Validated IKFast plugin** — Compiled for the exact OWR 6-DOF chain (`arm_manipulator` group).
- **Safety-critical watchdog** — `safety_node.py` with latched `/emergency_stop` topic, 0.05 rad margin.
- **Multi-pipeline MoveIt config** — Pilz, OMPL, CHOMP, STOMP switchable at runtime.
- **Gazebo 11 simulation** — `gazebo_ros_control`, tuned PID, `pick_place.world` + `factory.world`.
- **Robotiq 2F-140 gripper** — Prismatic `finger_joint` (0–40 mm) with action trajectory control.
- **Engineering docs** — `docs/TECHNICAL_REFERENCE.md`, `docs/ROS1_INDUSTRIAL_CHECKLIST.md`.
- **CI pipeline** — GitHub Actions (Ubuntu 20.04, ROS Noetic, `catkin_make` Release).

---

## ❓ FAQ

| Question | Answer |
|----------|--------|
| **Does this run on ROS 2?** | No. This is a ROS 1 Noetic reference baseline. The architecture is designed as a migration blueprint for MoveIt 2 / `ros2_control`. |
| **Can I use this on real hardware?** | The `ros_control` hardware interface is defined (Arduino Mega 2560 + RAMPS 1.4 + NEMA 17 steppers). You must implement the low-level driver and validate safety interlocks physically. |
| **Why IKFast instead of KDL/Trac-IK?** | Closed-form analytical IK gives deterministic sub-millisecond solves, no seed sensitivity, no local minima — critical for industrial repeatability. |
| **What does the safety node actually do?** | Monitors `/joint_states` @ 10 Hz; if any joint enters `limit ± 0.05 rad`, or hardware E-stop publishes `True`, it latches `/emergency_stop = True` and re-publishes until manual reset. |
| **How do I change the planning pipeline?** | Edit `owr_moveit_config/config/ompl_planning.yaml` / `pilz_cartesian_limits.yaml` or switch via `move_group` `planning_pipeline` parameter at runtime. |
| **Where are the PID gains?** | `owr_gazebo/config/gazebo_ros_control_params.yaml` (per-joint P/I/D/I_clamp). |

---

## 🗺 Roadmap (Planned — Not Shipped)

> These items are **not implemented** in this repository. They are documented here as architectural intent for downstream forks or ROS 2 migration.

- [ ] ROS 2 Humble / Iron port with MoveIt 2 + `ros2_control`
- [ ] `ros2_control` hardware interface for real Arduino/RAMPS stack
- [ ] Behavior-tree orchestration (BehaviorTree.CPP) replacing C++ state machine
- [ ] Isaac Sim / USD export for synthetic data generation
- [ ] Unit/integration test suite (rostest + pytest) in CI
- [ ] Docker multi-arch image (amd64/arm64) for edge deployment
- [ ] Formal verification of safety latch logic (TLA+ / model checking)

---

## 👥 Contributors

| | |
|---|---|
| **Sam Joseph Thimothy** | Robotics Software · Motion Planning · Safety Systems |
| | [![GitHub](https://img.shields.io/badge/GitHub-sam--black007-181717?logo=github)](https://github.com/sam-black007) |

*Sole author across 9 commits on `main` branch. Repository created as an industrial hardening reference for the OWR 6-DOF manipulator platform.*

---

## ⭐ Star History

If this reference architecture helps your workcell, consider starring the repo — it signals maintenance priority.

[![Star History Chart](https://api.star-history.com/svg?repos=sam-black007/prometheus-arm&type=Date)](https://star-history.com/#sam-black007/prometheus-arm&Date)

---

## 📄 License

Distributed under the **MIT License**. See [`LICENSE`](LICENSE) for full text.

```
Copyright (c) 2026 Sam Joseph Thimothy
```

---

<div align="center">
  <sub>Hardened with precision to turn academic robotics into robust industrial workcells.</sub>
</div>