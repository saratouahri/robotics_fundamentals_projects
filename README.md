# Robotics Fundamentals: Three Core Projects

A collection of three fundamental robotics simulation projects demonstrating essential concepts in robotics without ML/LLM complexity. These projects showcase core robotics algorithms and control systems.

## 📁 Project Structure

```
robotics_fundamentals_projects/
├── README.md (this file)
├── requirements.txt
├── project1_robot_arm_kinematics/
│   └── robot_arm_sim.py
├── project2_mobile_robot_navigation/
│   └── mobile_robot_sim.py
└── project3_multi_robot_coordination/
    └── multi_robot_sim.py
```

## 🚀 Quick Start

### Installation

```bash
# Install required dependencies
pip install -r requirements.txt

# Or install manually
pip install numpy matplotlib
```

### Running Projects

Each project can be run independently:

```bash
# Project 1: Robot Arm Kinematics
cd project1_robot_arm_kinematics
python robot_arm_sim.py

# Project 2: Mobile Robot Navigation
cd project2_mobile_robot_navigation
python mobile_robot_sim.py

# Project 3: Multi-Robot Coordination
cd project3_multi_robot_coordination
python multi_robot_sim.py
```

## 📚 Projects Overview

### Project 1: 3-DOF Robot Arm Kinematics

**Concepts:** Forward Kinematics, Inverse Kinematics, Trajectory Planning, Workspace Analysis

**What it demonstrates:**
- Forward kinematics: Computing end-effector position from joint angles
- Inverse kinematics: Computing joint angles to reach target positions
- Trajectory following: Planning and executing smooth paths
- Workspace computation: Determining reachable space
- Joint limits and constraints

**Key Outputs:**
- Forward kinematics visualizations for various configurations
- Inverse kinematics solutions with error analysis
- Circular trajectory following with keyframes
- Complete workspace map

**Technical Details:**
- 3-link planar robot arm
- Geometric inverse kinematics approach
- Joint angle limits enforcement
- Position error metrics

---

### Project 2: Mobile Robot Navigation

**Concepts:** Path Planning (A*), Obstacle Avoidance, Differential Drive Kinematics, Occupancy Grids

**What it demonstrates:**
- A* path planning algorithm on occupancy grids
- Grid-based environment representation
- Differential drive robot kinematics
- Simple navigation controller
- Collision detection
- Path following behavior

**Key Outputs:**
- Path planning through various obstacle configurations
- Navigation simulation with trajectory tracking
- Complex scenarios: mazes, scattered obstacles, narrow passages

**Technical Details:**
- 2D differential drive robot model
- Grid resolution: 0.1m
- 8-connected grid search
- Euclidean distance heuristic
- Velocity and acceleration limits

---

### Project 3: Multi-Robot Coordination

**Concepts:** Formation Control, Task Allocation, Swarm Behavior, Distributed Control

**What it demonstrates:**
- Multiple formation types: line, column, wedge, circle, grid
- Greedy task allocation algorithm
- Inter-robot collision avoidance
- Dynamic formation navigation
- Emergent swarm behavior (flocking)
- Distributed coordination

**Key Outputs:**
- Five different formation types with convergence analysis
- Multi-robot task allocation and execution
- Dynamic formation through waypoints
- Swarm flocking behavior simulation

**Technical Details:**
- Formation control with artificial potential fields
- Greedy nearest-neighbor task assignment
- Separation, cohesion, and alignment forces
- Velocity-based control with acceleration limits

## 🎯 Learning Objectives

After working through these projects, you will understand:

1. **Kinematics and Control**
   - Forward and inverse kinematics
   - Differential drive models
   - Velocity-based control

2. **Path Planning**
   - A* search algorithm
   - Occupancy grid mapping
   - Heuristic design

3. **Multi-Agent Systems**
   - Formation control algorithms
   - Task allocation strategies
   - Swarm intelligence principles

4. **Practical Robotics**
   - Collision detection and avoidance
   - Trajectory generation
   - Real-time constraints simulation

## 📊 Generated Visualizations

Each project generates detailed visualizations:

### Project 1
- `fk_*.png` - Forward kinematics configurations
- `ik_*.png` - Inverse kinematics solutions
- `trajectory_frame_*.png` - Trajectory following keyframes
- `workspace.png` - Reachable workspace analysis

### Project 2
- `path_planning_goal_*.png` - A* path planning results
- `navigation_simulation.png` - Complete navigation simulation
- `scenario_*.png` - Different obstacle scenarios

### Project 3
- `formation_*.png` - Five formation types
- `task_allocation.png` - Multi-robot task execution
- `dynamic_formation_snapshot_*.png` - Formation navigation
- `swarm_step_*.png` - Swarm behavior evolution

## 🔧 Technical Requirements

- Python 3.7+
- NumPy (numerical computations)
- Matplotlib (visualization)

No ROS, Gazebo, or other complex dependencies required. These are pure Python implementations for educational purposes.

## 📖 Algorithm Details

### Forward Kinematics (Project 1)
Uses chain rule of coordinate transformations:
```
x_end = L1*cos(θ1) + L2*cos(θ1+θ2) + L3*cos(θ1+θ2+θ3)
y_end = L1*sin(θ1) + L2*sin(θ2+θ2) + L3*sin(θ1+θ2+θ3)
```

### A* Path Planning (Project 2)
Cost function: `f(n) = g(n) + h(n)`
- g(n): actual cost from start
- h(n): heuristic (Euclidean distance to goal)
- 8-connected grid search with diagonal moves

### Formation Control (Project 3)
Artificial potential field approach:
- Attractive force to formation position
- Repulsive force from other robots
- Velocity saturation for stability

### Swarm Flocking (Project 3)
Three behavioral rules:
1. **Cohesion**: Move toward average position of neighbors
2. **Separation**: Avoid collisions with nearby robots
3. **Alignment**: Match velocity with neighbors

## 🎓 Educational Use

These projects are designed for:
- Learning fundamental robotics concepts
- Understanding algorithm implementation
- Preparing for robotics research (PhD applications)
- Teaching robotics fundamentals
- Quick prototyping and experimentation

## 🔬 Extensions and Improvements

Possible extensions for advanced study:

**Project 1:**
- Add redundancy resolution for 6-DOF arm
- Implement velocity and acceleration limits
- Add obstacle avoidance in joint space
- Real-time trajectory optimization

**Project 2:**
- Implement D* or RRT path planning
- Add dynamic obstacles
- Model uncertainty and localization
- Include SLAM (Simultaneous Localization and Mapping)

**Project 3:**
- Consensus-based task allocation
- Dynamic task generation
- Communication constraints
- Fault tolerance and resilience

## 📝 Code Quality

All code includes:
- Clear documentation and comments
- Type hints where applicable
- Modular, reusable classes
- Comprehensive demonstrations
- Error handling and validation
- Performance metrics and analysis

## 🤝 Contributing

These projects are educational examples. Feel free to:
- Extend with new algorithms
- Improve visualizations
- Add new demonstrations
- Optimize performance

## 📄 License

MIT License - Free for educational and research use.

## 👤 Author

Sara Touahri - Research-Oriented Engineer in Computer Science
- Specialization: AI/ML, Knowledge Graphs, NLP
- Expanding into: Robotics, Human-Robot Interaction

## 🙏 Acknowledgments

Developed as foundational robotics projects to demonstrate understanding of:
- Classical robotics algorithms
- Multi-agent systems
- Motion planning and control
- Distributed coordination

---

**Note:** These are pure simulations without hardware dependencies. For real robot deployment, consider:
- ROS/ROS2 for robot middleware
- Gazebo/PyBullet for physics simulation
- Real-time operating systems for hard real-time control
- Sensor fusion and state estimation algorithms
