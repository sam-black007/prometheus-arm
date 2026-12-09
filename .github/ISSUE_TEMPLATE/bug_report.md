---
name: Bug Report
about: Report a regression or unexpected behavior in the prometheus-arm stack
title: "[BUG] "
labels: bug
assignees: ''
---

## Environment (Required)

| Field | Value |
|-------|-------|
| **ROS Distro** | Noetic / Other: ______ |
| **Ubuntu Version** | 20.04 / Other: ______ |
| **Execution Target** | Gazebo 11 simulation / Real robot (specify hardware) |
| **Workspace Build** | `catkin_make` / `catkin tools` / Docker |
| **Commit / Branch** | `git rev-parse HEAD` output: ______ |

## Package / Component Involved

- [ ] `owr_description` (URDF, Xacro, meshes)
- [ ] `owr_gazebo` (worlds, spawn, PID controllers)
- [ ] `owr_moveit_config` (SRDF, kinematics, planning pipelines)
- [ ] `owr_manipulation` (C++ nodes: PickNPlace, ArmMotion; Python: safety_node.py)
- [ ] `owr_gripper_ikfast_arm_manipulator_plugin` (IKFast analytical solver)
- [ ] CI / GitHub Actions workflow
- [ ] Documentation / diagrams

## Description

**What happened?** (Clear, concise description of the bug)

**What did you expect to happen?**

## Steps to Reproduce

1. `roslaunch owr_gazebo robot_6dof_gazebo_spawn.launch gui:=true`
2. `roslaunch owr_moveit_config robot_6dof_moveit_sim.launch`
3. `rosrun owr_manipulation safety_node.py`
4. `rosrun owr_manipulation PickNPlace` (or ArmMotion)
5. ...

## Observed Behavior

- Terminal output / error messages (paste relevant logs, **not** full console dumps)
- RViz / Gazebo state (screenshots welcome)
- `/joint_states` frequency: `rostopic hz /joint_states` → ______ Hz
- `/emergency_stop` state: `rostopic echo /emergency_stop -n 1` → ______

## Joint / Planning Context (if applicable)

- Planning pipeline used: Pilz / OMPL / CHOMP / STOMP
- Goal type: Joint-space / Cartesian pose / Waypoints
- Joint(s) involved: BJ / SJ / EJ / W1J / W2J / W3J / finger_joint
- Near joint limits? (safety_node margin = 0.05 rad)

## Safety Impact

- [ ] No safety impact
- [ ] Safety node triggered E-Stop unexpectedly
- [ ] E-Stop failed to trigger when it should have
- [ ] Trajectory executed despite collision / limit breach
- [ ] Other: ______

## Additional Context

- Relevant parameter files modified? (e.g., `controllers.yaml`, `kinematics.yaml`, PID gains)
- Custom worlds / objects loaded?
- Any local patches not upstream?

---

⚠️ **Never paste secrets, tokens, API keys, or private SSH keys in this issue.**  
Sanitize any `rosparam` dumps or launch files before posting.