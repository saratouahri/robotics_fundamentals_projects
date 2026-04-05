# Project 3: Multi-Robot Coordination Simulator

A multi-agent robotics system demonstrating formation control, task allocation, collision avoidance, and emergent swarm behavior.

## Overview

This project simulates coordination of multiple robots with:
- Formation control (5 types)
- Distributed task allocation
- Inter-robot collision avoidance
- Dynamic formation navigation
- Emergent swarm behavior (flocking)

## Robot Configuration

- **Control Type:** Velocity-based (vx, vy)
- **Robot Radius:** 0.15 m
- **Max Speed:** 0.8 m/s
- **Max Acceleration:** 0.5 m/s²
- **Safety Distance:** 0.5 m (for collision avoidance)

## Demonstrations

### Demo 1: Formation Control

Tests 5 different formation types with 6 robots.

**Formation Types:**

1. **Line Formation**
   - Robots arranged in horizontal line
   - Equal spacing between robots
   - Spacing: 1.2 m

2. **Column Formation**
   - Robots arranged in vertical column
   - Equal spacing between robots
   - Spacing: 1.2 m

3. **Wedge Formation**
   - V-shaped formation
   - Leader at front
   - Others form symmetric V behind

4. **Circle Formation**
   - Robots evenly distributed on circle
   - Radius determined by spacing
   - Equal angular separation

5. **Grid Formation**
   - 2D grid arrangement
   - Square or rectangular pattern
   - Spacing: 1.2 m

**Metrics:**
- Average position error
- Maximum position error
- Convergence time

### Demo 2: Multi-Robot Task Allocation

5 robots assigned to 7 tasks using greedy allocation.

**Algorithm:** Greedy Nearest-Neighbor
- Repeatedly assigns closest robot-task pair
- Minimizes total initial distance
- Simple but effective for sparse scenarios

**Scenario:**
- 5 robots at initial positions
- 7 tasks at scattered locations
- Robots execute assigned tasks sequentially

**Outputs:**
- Task assignments with distances
- Completion times
- Final positions

### Demo 3: Dynamic Formation Navigation

8 robots maintain wedge formation while navigating through waypoints.

**Waypoint Path:**
```
(5, 5) → (9, 5) → (9, 9) → (5, 9) → (5, 5)
```

**Features:**
- Formation heading adapts to direction of travel
- Robots maintain relative positions
- Collision avoidance between team members
- Smooth transitions between waypoints

**Snapshots:**
- 4 keyframes showing formation at different stages

### Demo 4: Swarm Behavior (Flocking)

15 robots exhibit emergent flocking behavior.

**Behavioral Rules:**

1. **Cohesion** (k = 0.3)
   - Attraction toward average position of neighbors
   - Creates group cohesion

2. **Separation** (k = 1.5)
   - Repulsion from nearby robots
   - Prevents collisions

3. **Alignment** (k = 0.5)
   - Match velocity with neighbors
   - Creates coordinated movement

**Parameters:**
- Neighbor distance: 2.0 m
- Separation distance: 0.8 m
- Number of robots: 15

## Running the Simulation

```bash
python multi_robot_sim.py
```

## Output Files

**Formation Control:**
- `formation_line.png`
- `formation_column.png`
- `formation_wedge.png`
- `formation_circle.png`
- `formation_grid.png`

**Task Allocation:**
- `task_allocation.png`

**Dynamic Formation:**
- `dynamic_formation_snapshot_1.png`
- `dynamic_formation_snapshot_2.png`
- `dynamic_formation_snapshot_3.png`
- `dynamic_formation_snapshot_4.png`

**Swarm Behavior:**
- `swarm_step_50.png`
- `swarm_step_150.png`
- `swarm_step_300.png`

## Key Algorithms

### Formation Control

Uses artificial potential fields:

**Attractive Force (to formation position):**
```
F_attract = k_formation * (p_desired - p_current)
```

**Repulsive Force (from other robots):**
```
F_repel = k_obstacle * (1/d - 1/d_safe) * (p_current - p_other) / d
```

**Total Control:**
```
v = F_attract + F_repel
```

### Task Allocation

**Greedy Algorithm:**
```
while available_robots and available_tasks:
    find closest robot-task pair
    assign task to robot
    remove both from available lists
```

**Complexity:** O(n*m) where n=robots, m=tasks

### Swarm Flocking

**Three Forces:**

1. **Cohesion:**
```
F_cohesion = k_c * (mean(neighbor_positions) - robot_position)
```

2. **Separation:**
```
F_separation = Σ k_s * (1/d - 1/d_sep) * direction_away
```

3. **Alignment:**
```
F_alignment = k_a * (mean(neighbor_velocities) - robot_velocity)
```

**Total:**
```
F_total = F_cohesion + F_separation + F_alignment
```

## Formation Position Calculation

### Line Formation
```
x_i = center_x + (i - (n-1)/2) * spacing * cos(heading)
y_i = center_y + (i - (n-1)/2) * spacing * sin(heading)
```

### Circle Formation
```
angle_i = 2π * i / n + heading
x_i = center_x + radius * cos(angle_i)
y_i = center_y + radius * sin(angle_i)
```

### Wedge Formation
```
if i == 0:  # Leader
    x_i = center_x
    y_i = center_y
else:
    row = (i + 1) // 2
    side = ±1 (alternating)
    x_i = center_x - row * spacing * cos(heading)
    y_i = center_y - row * spacing * sin(heading) + side * offset
```

## Implementation Details

**Classes:**
- `Robot`: Individual robot with velocity control
- `FormationController`: Formation maintenance logic
- `TaskAllocator`: Task assignment and tracking

**Control Loop:**
1. Compute desired formation positions
2. Calculate control forces for each robot
3. Apply collision avoidance
4. Update robot velocities (with limits)
5. Integrate motion (update positions)

## Performance Metrics

The simulation reports:
- Formation convergence time
- Position error (average and max)
- Task completion times
- Number of collisions avoided
- Swarm cohesion metrics

## Collision Avoidance

**Strategy:**
- Monitor distances to all neighbors
- Apply repulsive force when too close
- Force magnitude inversely proportional to distance
- Smooth transitions (no hard switches)

**Safety margin:** 0.5 m minimum separation

## Limitations

- 2D motion only (no altitude)
- Point mass robots (no orientation dynamics)
- Perfect communication (no delays or failures)
- Global knowledge of neighbors
- No environmental obstacles in formation control
- Centralized formation calculation

## Future Enhancements

- [ ] Add consensus-based distributed control
- [ ] Implement auction-based task allocation
- [ ] Include communication constraints
- [ ] Add leader-follower formations
- [ ] Model communication delays and packet loss
- [ ] Implement fault tolerance (robot failures)
- [ ] Add environmental obstacles
- [ ] 3D formation control
- [ ] Dynamic task generation
- [ ] Energy-aware coordination

## Applications

This type of multi-robot coordination is used in:
- **Warehouse automation**: Fleet coordination
- **Agricultural robotics**: Coordinated harvesting
- **Search and rescue**: Area coverage
- **Military**: Formation flying, convoy protection
- **Entertainment**: Drone light shows
- **Environmental monitoring**: Sensor networks

## Research Connections

The algorithms implemented here relate to:
- Distributed control theory
- Game theory (task allocation)
- Swarm intelligence
- Multi-agent systems
- Collective behavior
- Emergent phenomena
