# Project 1: 3-DOF Robot Arm Kinematics Simulator

A comprehensive simulation of a 3-degree-of-freedom planar robot arm demonstrating forward kinematics, inverse kinematics, trajectory planning, and workspace analysis.

## Overview

This project simulates a 3-link planar robot arm with the following capabilities:
- Forward kinematics calculation
- Geometric inverse kinematics
- Circular trajectory following
- Workspace visualization
- Joint limit enforcement

## Robot Configuration

- **Link 1 Length:** 1.0 m
- **Link 2 Length:** 0.8 m
- **Link 3 Length:** 0.6 m
- **Total Reach:** 2.4 m (fully extended)
- **Joint Limits:**
  - θ1: [-180°, 180°]
  - θ2: [-90°, 90°]
  - θ3: [-90°, 90°]

## Demonstrations

### Demo 1: Forward Kinematics
Tests 4 different joint configurations and computes end-effector positions.

**Configurations tested:**
1. Home position (all joints at 0°)
2. Configuration 1 (45°, 30°, -30°)
3. Configuration 2 (90°, -45°, 45°)
4. Configuration 3 (-60°, 60°, 0°)

### Demo 2: Inverse Kinematics
Attempts to reach 4 target positions using geometric IK.

**Targets tested:**
- (1.5, 1.0) - Reachable
- (0.5, 1.5) - Reachable
- (2.0, 0.5) - Reachable
- (-1.0, 1.0) - Reachable

Reports position error for verification.

### Demo 3: Trajectory Following
Follows a circular trajectory with 50 waypoints.

**Trajectory parameters:**
- Center: (1.2, 0.8)
- Radius: 0.4 m
- Waypoints: 50

Generates keyframe visualizations at 0%, 25%, 50%, and 75% completion.

### Demo 4: Workspace Analysis
Computes reachable workspace by sampling joint space.

**Sampling:**
- θ1: 30 samples
- θ2: 30 samples
- θ3: 30 samples
- Total points: 27,000

## Running the Simulation

```bash
python robot_arm_sim.py
```

## Output Files

- `fk_home_position.png` - Home configuration
- `fk_configuration_1.png` - Config 1
- `fk_configuration_2.png` - Config 2
- `fk_configuration_3.png` - Config 3
- `ik_target_1.png` - IK solution 1
- `ik_target_2.png` - IK solution 2
- `ik_target_3.png` - IK solution 3
- `ik_target_4.png` - IK solution 4
- `trajectory_frame_0.png` - Trajectory start
- `trajectory_frame_*.png` - Trajectory keyframes
- `workspace.png` - Reachable workspace

## Key Concepts

### Forward Kinematics
Computes end-effector position from joint angles using transformation matrices:

```
Position = f(θ1, θ2, θ3)
```

### Inverse Kinematics
Solves for joint angles given desired end-effector position:

```
(θ1, θ2, θ3) = f^(-1)(x, y)
```

Uses geometric approach for 2-link system with simplified 3rd link.

### Workspace
The set of all points reachable by the end-effector. Bounded by:
- Maximum reach: L1 + L2 + L3
- Minimum reach: |L1 - L2 - L3|
- Joint angle limits

## Performance Metrics

The simulation reports:
- Forward kinematics computation time
- Inverse kinematics solution quality (position error)
- Trajectory following accuracy
- Workspace coverage

## Implementation Details

**Classes:**
- `RobotArm3DOF`: Main robot arm simulator
  - Methods: `forward_kinematics()`, `inverse_kinematics()`, `compute_workspace()`

**Algorithms:**
- Forward kinematics: Chain rule of transformations
- Inverse kinematics: Geometric (law of cosines)
- Joint limits: Clipping with configurable bounds

## Limitations

- 2D planar motion only (3-DOF)
- Simplified IK assumes horizontal end-effector
- No dynamics (kinematic model only)
- No collision checking between links
- No joint velocity/acceleration limits

## Future Enhancements

- [ ] Add 6-DOF spatial manipulator
- [ ] Implement Jacobian-based IK
- [ ] Add joint velocity limits
- [ ] Include self-collision checking
- [ ] Real-time trajectory optimization
- [ ] Dynamic model with torque control
