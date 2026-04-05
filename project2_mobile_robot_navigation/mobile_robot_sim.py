"""
Project 2: Mobile Robot Navigation Simulator
Demonstrates: Path Planning (A*), Obstacle Avoidance, Differential Drive Kinematics, Localization
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
import heapq
from collections import deque


class MobileRobot:
    """2D differential drive mobile robot"""
    
    def __init__(self, x=0.0, y=0.0, theta=0.0, wheel_base=0.3, wheel_radius=0.05):
        # Pose (x, y, theta)
        self.x = x
        self.y = y
        self.theta = theta  # orientation in radians
        
        # Robot parameters
        self.wheel_base = wheel_base  # distance between wheels
        self.wheel_radius = wheel_radius
        self.robot_radius = 0.2  # for collision detection
        
        # Control limits
        self.max_linear_velocity = 0.5  # m/s
        self.max_angular_velocity = 1.0  # rad/s
        
        # State history for visualization
        self.trajectory = [(x, y)]
    
    def update_pose(self, v, omega, dt):
        """
        Update robot pose using differential drive kinematics
        v: linear velocity (m/s)
        omega: angular velocity (rad/s)
        dt: time step (s)
        """
        # Limit velocities
        v = np.clip(v, -self.max_linear_velocity, self.max_linear_velocity)
        omega = np.clip(omega, -self.max_angular_velocity, self.max_angular_velocity)
        
        # Update pose using differential drive model
        self.x += v * np.cos(self.theta) * dt
        self.y += v * np.sin(self.theta) * dt
        self.theta += omega * dt
        
        # Normalize theta to [-pi, pi]
        self.theta = np.arctan2(np.sin(self.theta), np.cos(self.theta))
        
        # Record trajectory
        self.trajectory.append((self.x, self.y))
    
    def get_pose(self):
        """Return current pose"""
        return (self.x, self.y, self.theta)
    
    def distance_to(self, point):
        """Calculate distance to a point"""
        return np.sqrt((self.x - point[0])**2 + (self.y - point[1])**2)
    
    def reset_trajectory(self):
        """Clear trajectory history"""
        self.trajectory = [(self.x, self.y)]


class GridMap:
    """Grid-based occupancy map for navigation"""
    
    def __init__(self, width=20, height=20, resolution=0.1):
        self.width = width  # meters
        self.height = height
        self.resolution = resolution  # meters per cell
        
        # Create grid
        self.grid_width = int(width / resolution)
        self.grid_height = int(height / resolution)
        self.grid = np.zeros((self.grid_height, self.grid_width), dtype=np.uint8)
        
        # 0 = free, 1 = occupied
        self.obstacles = []
    
    def add_rectangle_obstacle(self, x, y, width, height):
        """Add rectangular obstacle to map"""
        self.obstacles.append(('rect', x, y, width, height))
        
        # Mark grid cells as occupied
        x_start = int(x / self.resolution)
        x_end = int((x + width) / self.resolution)
        y_start = int(y / self.resolution)
        y_end = int((y + height) / self.resolution)
        
        x_start = max(0, x_start)
        x_end = min(self.grid_width, x_end)
        y_start = max(0, y_start)
        y_end = min(self.grid_height, y_end)
        
        self.grid[y_start:y_end, x_start:x_end] = 1
    
    def add_circle_obstacle(self, x, y, radius):
        """Add circular obstacle to map"""
        self.obstacles.append(('circle', x, y, radius))
        
        # Mark grid cells within circle as occupied
        center_i = int(x / self.resolution)
        center_j = int(y / self.resolution)
        radius_cells = int(radius / self.resolution)
        
        for i in range(max(0, center_i - radius_cells - 1), 
                      min(self.grid_width, center_i + radius_cells + 2)):
            for j in range(max(0, center_j - radius_cells - 1), 
                          min(self.grid_height, center_j + radius_cells + 2)):
                cell_x = i * self.resolution
                cell_y = j * self.resolution
                
                if np.sqrt((cell_x - x)**2 + (cell_y - y)**2) <= radius:
                    self.grid[j, i] = 1
    
    def is_collision(self, x, y, robot_radius=0.2):
        """Check if position collides with obstacles"""
        # Convert to grid coordinates
        i = int(x / self.resolution)
        j = int(y / self.resolution)
        
        # Check bounds
        if i < 0 or i >= self.grid_width or j < 0 or j >= self.grid_height:
            return True
        
        # Check collision with safety margin
        radius_cells = int(robot_radius / self.resolution) + 1
        
        for di in range(-radius_cells, radius_cells + 1):
            for dj in range(-radius_cells, radius_cells + 1):
                ni, nj = i + di, j + dj
                if 0 <= ni < self.grid_width and 0 <= nj < self.grid_height:
                    if self.grid[nj, ni] == 1:
                        return True
        
        return False
    
    def world_to_grid(self, x, y):
        """Convert world coordinates to grid coordinates"""
        i = int(x / self.resolution)
        j = int(y / self.resolution)
        return (i, j)
    
    def grid_to_world(self, i, j):
        """Convert grid coordinates to world coordinates"""
        x = i * self.resolution
        y = j * self.resolution
        return (x, y)


class AStarPlanner:
    """A* path planning algorithm"""
    
    def __init__(self, grid_map):
        self.map = grid_map
    
    def heuristic(self, a, b):
        """Euclidean distance heuristic"""
        return np.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def get_neighbors(self, node):
        """Get valid neighboring cells (8-connected)"""
        i, j = node
        neighbors = []
        
        # 8 directions
        for di in [-1, 0, 1]:
            for dj in [-1, 0, 1]:
                if di == 0 and dj == 0:
                    continue
                
                ni, nj = i + di, j + dj
                
                # Check bounds
                if 0 <= ni < self.map.grid_width and 0 <= nj < self.map.grid_height:
                    # Check if free
                    if self.map.grid[nj, ni] == 0:
                        neighbors.append((ni, nj))
        
        return neighbors
    
    def plan(self, start, goal):
        """
        A* path planning
        Returns: list of (x, y) waypoints in world coordinates or None if no path
        """
        # Convert to grid coordinates
        start_grid = self.map.world_to_grid(start[0], start[1])
        goal_grid = self.map.world_to_grid(goal[0], goal[1])
        
        # Check if start or goal is in collision
        if self.map.grid[start_grid[1], start_grid[0]] == 1:
            print("Start position in collision!")
            return None
        
        if self.map.grid[goal_grid[1], goal_grid[0]] == 1:
            print("Goal position in collision!")
            return None
        
        # A* algorithm
        open_set = []
        heapq.heappush(open_set, (0, start_grid))
        
        came_from = {}
        g_score = {start_grid: 0}
        f_score = {start_grid: self.heuristic(start_grid, goal_grid)}
        
        while open_set:
            _, current = heapq.heappop(open_set)
            
            # Goal reached
            if current == goal_grid:
                # Reconstruct path
                path = []
                while current in came_from:
                    x, y = self.map.grid_to_world(current[0], current[1])
                    path.append((x, y))
                    current = came_from[current]
                
                # Add start
                path.append(start)
                path.reverse()
                
                return path
            
            # Explore neighbors
            for neighbor in self.get_neighbors(current):
                # Cost to neighbor (higher cost for diagonal moves)
                move_cost = 1.0 if abs(neighbor[0] - current[0]) + abs(neighbor[1] - current[1]) == 1 else 1.414
                tentative_g_score = g_score[current] + move_cost
                
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal_grid)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        print("No path found!")
        return None


class SimpleController:
    """Simple navigation controller"""
    
    def __init__(self, kp_linear=0.5, kp_angular=2.0):
        self.kp_linear = kp_linear
        self.kp_angular = kp_angular
    
    def compute_control(self, robot, waypoint):
        """
        Compute control commands to reach waypoint
        Returns: (v, omega) - linear and angular velocities
        """
        # Calculate distance and angle to waypoint
        dx = waypoint[0] - robot.x
        dy = waypoint[1] - robot.y
        
        distance = np.sqrt(dx**2 + dy**2)
        target_angle = np.arctan2(dy, dx)
        
        # Angle error (normalized to [-pi, pi])
        angle_error = np.arctan2(np.sin(target_angle - robot.theta), 
                                 np.cos(target_angle - robot.theta))
        
        # Control laws
        v = self.kp_linear * distance
        omega = self.kp_angular * angle_error
        
        return v, omega


def visualize_navigation(grid_map, robot, path=None, goal=None, title="Navigation", save_path=None):
    """Visualize robot, obstacles, and path"""
    fig, ax = plt.subplots(figsize=(12, 12))
    
    # Draw obstacles
    for obs in grid_map.obstacles:
        if obs[0] == 'rect':
            _, x, y, w, h = obs
            rect = Rectangle((x, y), w, h, facecolor='gray', edgecolor='black', linewidth=2)
            ax.add_patch(rect)
        elif obs[0] == 'circle':
            _, x, y, r = obs
            circle = Circle((x, y), r, facecolor='gray', edgecolor='black', linewidth=2)
            ax.add_patch(circle)
    
    # Draw path
    if path:
        path_x = [p[0] for p in path]
        path_y = [p[1] for p in path]
        ax.plot(path_x, path_y, 'g--', linewidth=2, alpha=0.7, label='Planned Path')
        
        # Draw waypoints
        ax.plot(path_x, path_y, 'go', markersize=6, alpha=0.5)
    
    # Draw robot trajectory
    if len(robot.trajectory) > 1:
        traj_x = [p[0] for p in robot.trajectory]
        traj_y = [p[1] for p in robot.trajectory]
        ax.plot(traj_x, traj_y, 'b-', linewidth=2, alpha=0.8, label='Robot Trajectory')
    
    # Draw robot
    robot_circle = Circle((robot.x, robot.y), robot.robot_radius, 
                          facecolor='blue', edgecolor='darkblue', linewidth=2, alpha=0.6)
    ax.add_patch(robot_circle)
    
    # Draw robot orientation
    arrow_length = robot.robot_radius * 1.5
    dx = arrow_length * np.cos(robot.theta)
    dy = arrow_length * np.sin(robot.theta)
    ax.arrow(robot.x, robot.y, dx, dy, head_width=0.1, head_length=0.1, 
             fc='darkblue', ec='darkblue', linewidth=2)
    
    # Draw goal
    if goal:
        ax.plot(goal[0], goal[1], 'r*', markersize=20, label='Goal', markeredgewidth=2)
        goal_circle = Circle(goal, 0.3, fill=False, edgecolor='red', linewidth=2, linestyle='--')
        ax.add_patch(goal_circle)
    
    # Draw start position
    if robot.trajectory:
        start = robot.trajectory[0]
        ax.plot(start[0], start[1], 'g^', markersize=15, label='Start', markeredgewidth=2)
    
    # Formatting
    ax.set_xlim(-1, grid_map.width + 1)
    ax.set_ylim(-1, grid_map.height + 1)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', fontsize=10)
    ax.set_xlabel('X Position (m)', fontsize=12)
    ax.set_ylabel('Y Position (m)', fontsize=12)
    ax.set_title(title, fontsize=14, fontweight='bold')
    
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
    
    plt.tight_layout()
    return fig, ax


def demo_path_planning():
    """Demo 1: Path Planning with A*"""
    print("=" * 60)
    print("DEMO 1: A* Path Planning")
    print("=" * 60)
    
    # Create environment
    grid_map = GridMap(width=20, height=20, resolution=0.1)
    
    # Add obstacles
    grid_map.add_rectangle_obstacle(5, 3, 3, 8)
    grid_map.add_rectangle_obstacle(12, 6, 2, 10)
    grid_map.add_circle_obstacle(8, 15, 2)
    grid_map.add_rectangle_obstacle(2, 12, 4, 2)
    
    # Create planner
    planner = AStarPlanner(grid_map)
    
    # Plan paths for different goals
    start = (2, 2)
    goals = [(18, 18), (15, 3), (5, 18)]
    
    for i, goal in enumerate(goals):
        print(f"\nPlanning path from {start} to {goal}...")
        
        path = planner.plan(start, goal)
        
        if path:
            print(f"  ✓ Path found with {len(path)} waypoints")
            print(f"  Path length: {sum(np.sqrt((path[i+1][0]-path[i][0])**2 + (path[i+1][1]-path[i][1])**2) for i in range(len(path)-1)):.2f}m")
        else:
            print("  ✗ No path found!")
            continue
        
        # Visualize
        robot = MobileRobot(start[0], start[1], 0)
        visualize_navigation(grid_map, robot, path, goal, 
                           title=f"A* Path Planning - Goal {i+1}",
                           save_path=f'project2_mobile_robot_navigation/path_planning_goal_{i+1}.png')
        plt.close()
    
    print("\n✓ Path planning demo complete.")


def demo_navigation_control():
    """Demo 2: Navigation with Path Following"""
    print("\n" + "=" * 60)
    print("DEMO 2: Path Following with Simple Controller")
    print("=" * 60)
    
    # Create environment
    grid_map = GridMap(width=20, height=20, resolution=0.1)
    grid_map.add_rectangle_obstacle(8, 3, 2, 10)
    grid_map.add_circle_obstacle(5, 15, 1.5)
    grid_map.add_rectangle_obstacle(14, 8, 3, 5)
    
    # Plan path
    planner = AStarPlanner(grid_map)
    start = (2, 2)
    goal = (18, 18)
    
    print(f"Planning path from {start} to {goal}...")
    path = planner.plan(start, goal)
    
    if not path:
        print("Failed to find path!")
        return
    
    print(f"✓ Path found with {len(path)} waypoints")
    
    # Create robot and controller
    robot = MobileRobot(start[0], start[1], np.pi/4)
    controller = SimpleController(kp_linear=0.8, kp_angular=3.0)
    
    # Simulate navigation
    dt = 0.1  # time step
    current_waypoint_idx = 1
    waypoint_threshold = 0.3
    
    print("\nSimulating navigation...")
    
    simulation_steps = 0
    max_steps = 1000
    
    while current_waypoint_idx < len(path) and simulation_steps < max_steps:
        current_waypoint = path[current_waypoint_idx]
        
        # Compute control
        v, omega = controller.compute_control(robot, current_waypoint)
        
        # Update robot
        robot.update_pose(v, omega, dt)
        
        # Check if waypoint reached
        if robot.distance_to(current_waypoint) < waypoint_threshold:
            current_waypoint_idx += 1
            print(f"  Waypoint {current_waypoint_idx}/{len(path)} reached")
        
        simulation_steps += 1
        
        # Check collision
        if grid_map.is_collision(robot.x, robot.y, robot.robot_radius):
            print("  ✗ Collision detected!")
            break
    
    # Check if goal reached
    goal_distance = robot.distance_to(goal)
    if goal_distance < 0.5:
        print(f"\n✓ Goal reached! Final distance: {goal_distance:.2f}m")
    else:
        print(f"\n✗ Goal not reached. Distance: {goal_distance:.2f}m")
    
    print(f"Simulation completed in {simulation_steps} steps ({simulation_steps * dt:.1f}s)")
    
    # Visualize final result
    visualize_navigation(grid_map, robot, path, goal,
                        title="Path Following Simulation",
                        save_path='project2_mobile_robot_navigation/navigation_simulation.png')
    plt.close()
    
    print("✓ Navigation control demo complete.")


def demo_obstacle_scenarios():
    """Demo 3: Different Obstacle Scenarios"""
    print("\n" + "=" * 60)
    print("DEMO 3: Complex Obstacle Scenarios")
    print("=" * 60)
    
    scenarios = [
        {
            'name': 'Maze',
            'obstacles': [
                ('rect', 0, 8, 12, 1),
                ('rect', 8, 0, 1, 12),
                ('rect', 5, 12, 10, 1),
                ('rect', 3, 4, 8, 1),
            ],
            'start': (1, 1),
            'goal': (18, 18)
        },
        {
            'name': 'Scattered_Circles',
            'obstacles': [
                ('circle', 5, 5, 1.5),
                ('circle', 10, 8, 1.8),
                ('circle', 15, 5, 1.2),
                ('circle', 8, 15, 1.5),
                ('circle', 14, 14, 1.3),
            ],
            'start': (2, 2),
            'goal': (18, 18)
        },
        {
            'name': 'Narrow_Passage',
            'obstacles': [
                ('rect', 0, 0, 8, 8),
                ('rect', 12, 0, 8, 8),
                ('rect', 0, 12, 8, 8),
                ('rect', 12, 12, 8, 8),
            ],
            'start': (1, 10),
            'goal': (19, 10)
        }
    ]
    
    for scenario in scenarios:
        print(f"\nScenario: {scenario['name']}")
        
        # Create map
        grid_map = GridMap(width=20, height=20, resolution=0.1)
        
        for obs in scenario['obstacles']:
            if obs[0] == 'rect':
                grid_map.add_rectangle_obstacle(obs[1], obs[2], obs[3], obs[4])
            elif obs[0] == 'circle':
                grid_map.add_circle_obstacle(obs[1], obs[2], obs[3])
        
        # Plan path
        planner = AStarPlanner(grid_map)
        path = planner.plan(scenario['start'], scenario['goal'])
        
        if path:
            print(f"  ✓ Path found: {len(path)} waypoints")
        else:
            print(f"  ✗ No path found")
        
        # Visualize
        robot = MobileRobot(scenario['start'][0], scenario['start'][1], 0)
        visualize_navigation(grid_map, robot, path, scenario['goal'],
                           title=f"Scenario: {scenario['name'].replace('_', ' ')}",
                           save_path=f'project2_mobile_robot_navigation/scenario_{scenario["name"].lower()}.png')
        plt.close()
    
    print("\n✓ Obstacle scenarios demo complete.")


if __name__ == "__main__":
    print("\n" + "🤖 " * 20)
    print("PROJECT 2: MOBILE ROBOT NAVIGATION SIMULATOR")
    print("🤖 " * 20 + "\n")
    
    # Run all demonstrations
    demo_path_planning()
    demo_navigation_control()
    demo_obstacle_scenarios()
    
    print("\n" + "=" * 60)
    print("ALL DEMOS COMPLETE!")
    print("=" * 60)
    print("\nGenerated files:")
    print("  - Path planning: path_planning_goal_*.png")
    print("  - Navigation simulation: navigation_simulation.png")
    print("  - Scenario tests: scenario_*.png")
    print("\nKey Concepts Demonstrated:")
    print("  ✓ A* Path Planning Algorithm")
    print("  ✓ Occupancy Grid Mapping")
    print("  ✓ Differential Drive Kinematics")
    print("  ✓ Simple Navigation Controller")
    print("  ✓ Collision Detection")
    print("  ✓ Trajectory Following")
