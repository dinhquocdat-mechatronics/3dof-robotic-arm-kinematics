# 3dof-robotic-arm-kinematics
# 3-DOF Robotic Arm — Kinematic & Dynamic Modeling

<!-- TODO: Thay ảnh demo/kết quả nổi bật nhất của bạn vào đây, đặt trong thư mục /images -->
![Robotic Arm Simulation](images/arm_demo.png)

## Overview

This project presents the kinematic and dynamic modeling of a 3-DOF robotic
arm, developed as part of research at the **Robot & AI Technology Convergence
Laboratory (RATECT Lab)**. The work focuses on optimizing joint torque and
path planning for automated pick-and-place / manipulation tasks, with motion
simulated and validated in MATLAB/Simulink prior to physical deployment.

## Background
The project was carried out at RATECT Lab (2025–Current) to explore control
and motion-planning strategies for low-DOF manipulators used in automated
systems, with techniques directly transferable to industrial robotics and
electric-vehicle assembly automation.

## Objectives

- Derive the forward and inverse kinematic models of a 3-DOF robotic arm
- Build a dynamic model to analyze and optimize joint torque requirements
- Design a path-planning strategy for smooth, accurate end-effector motion
- Simulate and validate motion to minimize overshoot and ensure smooth
  acceleration profiles before physical deployment

## Technical Approach

### 1. Kinematic Modeling
- Defined the arm's geometry and joint configuration
- Derived forward kinematics to map joint angles to end-effector position
- Derived inverse kinematics to compute joint angles for a desired end-effector pose

### 2. Dynamic Modeling
- Modeled link inertia, mass distribution, and gravitational/Coriolis effects
- Computed joint torque requirements across the workspace
- Identified and optimized configurations that minimize peak torque demand

### 3. Path & Trajectory Planning
- Generated joint-space trajectories for point-to-point motion
- Applied trajectory smoothing to avoid abrupt velocity/acceleration changes

### 4. Simulation & Validation
- Simulated full arm motion in MATLAB/Simulink
- Verified positional accuracy at the end-effector
- Evaluated overshoot and acceleration smoothness across test trajectories

## Tools & Technologies

| Category | Tools |
|---|---|
| Modeling & Simulation | MATLAB, Simulink |
| Control | PID / trajectory tracking |
| CAD (if applicable) | SolidWorks |
| Math reference | Denavit–Hartenberg convention |

## Results

<!-- TODO: Chèn ảnh/đồ thị thật của bạn — đây là phần nhà tuyển dụng xem nhiều nhất -->

| Metric | Result |
|---|---|
| End-effector position accuracy |  ±5 mm |
| Overshoot |  10.5% |
| Peak joint torque |  5% |

![Joint Torque Profile](images/torque_profile.png)
![End-Effector Trajectory](images/trajectory.png)

## Repository Structure

```
3dof-robotic-arm-kinematics/
├── README.md
├── images/
│   ├── arm_demo.png
│   ├── torque_profile.png
│   └── trajectory.png
├── src/
│   ├── forward_kinematics.m
│   ├── inverse_kinematics.m
│   ├── dynamics_model.m
│   └── trajectory_planning.m
├── models/
│   └── arm_simulation.slx
└── docs/
    └── derivation_notes.pdf   (optional: hand derivations / report)
```

## How to Run

1. Clone the repository:
   ```bash
   git clone https://github.com/<your-username>/3dof-robotic-arm-kinematics.git
   ```
2. Open MATLAB and navigate to the project folder
3. Run `src/forward_kinematics.m` and `src/inverse_kinematics.m` to verify the kinematic models
4. Open `models/arm_simulation.slx` in Simulink and click **Run** to view the full motion simulation

## Key Learnings / Future Work

<!-- TODO: Viết 2-3 ý bạn rút ra được, hoặc hướng phát triển tiếp theo -->
- Insight gained about torque–trajectory trade-offs
- Potential next step: extend to a 6-DOF arm or add real-time control via STM32

## Author

**Dinh Quoc Dat** — Mechatronics Engineering Student, HCMUTE
📧 datquocdinh.mechatronics@gmail.com | [LinkedIn](https://linkedin.com/in/dinh-quoc-dat-056329415)
