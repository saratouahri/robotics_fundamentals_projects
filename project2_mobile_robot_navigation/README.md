# Project 2: Mobile Robot Navigation Simulator

A complete 2D mobile robot navigation system with A* path planning, obstacle avoidance, and differential drive kinematics.

## Overview

This project simulates a differential drive mobile robot navigating through environments with obstacles using:
- A* path planning algorithm
- Grid-based occupancy mapping
- Simple navigation controller
- Collision detection
- Real-time trajectory tracking

## Robot Configuration

- **Type:** Differential drive (two independently controlled wheels)
- **Wheel Base:** 0.3 m
- **Wheel Radius:** 0.05 m
- **Robot Radius:** 0.2 m (for collision detection)
- **Max Linear Velocity:** 0.5 m/s
- **Max Angular Velocity:** 1.0 rad/s

## Environment

- **Map Size:** 20m × 20m
- **Grid Resolution:** 0.1 m/cell (200 × 200 cells)
- **Obstacle Types:** Rectangles and circles
- **Search Space:** 8-connected grid (allows diagonal movement)

## Demonstrations

### Demo 1: A* Path Planning
Plans paths to 3 different goals in an environment with mixed obstacles.

**Obstacles:**
- Rectangle: (5, 3) 3m × 8m
- Rectangle: (12, 6) 2m × 10m
- Circle: center (8, 15), radius 2m
- Rectangle: (2, 12) 4m × 2m

**Goals tested:**
1. (18, 18) - Diagonal navigation
2. (15, 3) - Lower right corner
3. (5, 18) - Upper left area

### Demo 2: Navigation with Path Following
Complete simulation from path planning through execution.

**Features:**
- A* path generation
- Waypoint-based navigation
- Collision detection during execution
- Velocity control with limits
- Real-time trajectory visualization

**Controller parameters:**
- Proportional gain (linear): 0.8
- Proportional gain (angular): 3.0
- Waypoint threshold: 0.3 m

### Demo 3: Complex Obstacle Scenarios
Tests navigation in three challenging environments:

#### Scenario 1: Maze
Multiple perpendicular walls creating corridors.

#### Scenario 2: Scattered Circles
5 circular obstacles with varying radii (1.2-1.8m).

#### Scenario 3: Narrow Passage
Four large corner obstacles creating narrow passages.

## Running the Simulation

```bash
python mobile_robot_sim.py
```

## Output Files

- `path_planning_goal_1.png` - Path to goal 1
- `path_planning_goal_2.png` - Path to goal 2
- `path_planning_goal_3.png` - Path to goal 3
- `navigation_simulation.png` - Complete navigation run
- `scenario_maze.png` - Maze scenario
- `scenario_scattered_circles.png` - Scattered obstacles
- `scenario_narrow_passage.png` - Narrow passage

## Key Algorithms

### A* Path Planning

**Cost Function:**
```
f(n) = g(n) + h(n)
```
- g(n): Actual cost from start to node n
- h(n): Heuristic estimate from n to goal (Euclidean distance)

**Features:**
- 8-connected grid search
- Diagonal movement cost: √2
- Straight movement cost: 1.0
- Admissible heuristic (guarantees optimal path)

### Differential Drive Kinematics

**State Update:**
```
x(t+dt) = x(t) + v*cos(θ)*dt
y(t+dt) = y(t) + v*sin(θ)*dt
θ(t+dt) = θ(t) + ω*dt
```

Where:
- v: linear velocity
- ω: angular velocity
- θ: robot orientation

### Simple Navigation Controller

**Control Law:**
```
v = kp_linear * distance_to_waypoint
ω = kp_angular * angle_error
```

## Performance Metrics

The simulation reports:
- Path length (meters)
- Number of waypoints
- Planning time
- Execution time
- Final goal distance (error)
- Collision status

## Implementation Details

**Classes:**
- `MobileRobot`: Differential drive robot model
- `GridMap`: Occupancy grid representation
- `AStarPlanner`: A* path planning algorithm
- `SimpleController`: Waypoint-following controller

**Key Methods:**
- `plan()`: A* search implementation
- `update_pose()`: Kinematic model integration
- `is_collision()`: Grid-based collision checking
- `compute_control()`: Control command generation

## Collision Detection

Uses grid-based approach with safety margin:
1. Convert robot position to grid coordinates
2. Check cells within robot radius
3. Add safety margin (radius_cells + 1)
4. Return collision if any cell is occupied

## Path Planning Details

**Search Strategy:**
- Priority queue (heap) for open set
- Visited set for closed nodes
- Backtracking for path reconstruction

**Optimizations:**
- Early termination on goal reach
- Efficient neighbor generation
- Heuristic-guided search

## Limitations

- 2D motion only (no 3D or rough terrain)
- Perfect state knowledge (no localization error)
- Static obstacles (no dynamic obstacles)
- Simple controller (no advanced path tracking)
- No uncertainty modeling

## Future Enhancements

- [ ] Add dynamic obstacles
- [ ] Implement D* or RRT path planning
- [ ] Include sensor simulation (lidar, camera)
- [ ] Add SLAM for mapping and localization
- [ ] Implement MPC or pure pursuit controller
- [ ] Model slip and uncertainty
- [ ] Multi-robot path planning with collision avoidance
