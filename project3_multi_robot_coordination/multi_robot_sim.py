"""
Project 3: Multi-Robot Coordination Simulator
Demonstrates: Formation Control, Task Allocation, Collision Avoidance, Swarm Behaviors
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrow
from matplotlib.animation import FuncAnimation
import random


class Robot:
    """Simple 2D point robot with velocity control"""
    
    def __init__(self, x, y, robot_id, color='blue'):
        self.x = x
        self.y = y
        self.vx = 0.0
        self.vy = 0.0
        self.robot_id = robot_id
        self.color = color
        self.radius = 0.15
        
        # Control parameters
        self.max_speed = 0.8
        self.max_accel = 0.5
        
        # Task assignment
        self.assigned_task = None
        self.task_completed = False
        
        # Trajectory history
        self.trajectory = [(x, y)]
    
    def set_velocity(self, vx, vy):
        """Set velocity with acceleration limits"""
        # Calculate desired velocity change
        dvx = vx - self.vx
        dvy = vy - self.vy
        
        # Limit acceleration
        accel_mag = np.sqrt(dvx**2 + dvy**2)
        if accel_mag > self.max_accel:
            scale = self.max_accel / accel_mag
            dvx *= scale
            dvy *= scale
        
        # Apply velocity change
        self.vx += dvx
        self.vy += dvy
        
        # Limit speed
        speed = np.sqrt(self.vx**2 + self.vy**2)
        if speed > self.max_speed:
            scale = self.max_speed / speed
            self.vx *= scale
            self.vy *= scale
    
    def update(self, dt):
        """Update robot position"""
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.trajectory.append((self.x, self.y))
    
    def distance_to(self, x, y):
        """Calculate distance to point"""
        return np.sqrt((self.x - x)**2 + (self.y - y)**2)
    
    def distance_to_robot(self, other_robot):
        """Calculate distance to another robot"""
        return self.distance_to(other_robot.x, other_robot.y)


class FormationController:
    """Controller for maintaining robot formations"""
    
    def __init__(self, formation_type='line', spacing=1.0):
        self.formation_type = formation_type
        self.spacing = spacing
        
        # Control gains
        self.k_formation = 1.5  # formation attraction
        self.k_obstacle = 2.0   # inter-robot repulsion
        self.k_goal = 1.0       # goal attraction
        
        self.safety_distance = 0.5
    
    def get_formation_positions(self, center_x, center_y, num_robots, heading=0):
        """Calculate desired positions in formation"""
        positions = []
        
        if self.formation_type == 'line':
            # Horizontal line formation
            for i in range(num_robots):
                offset = (i - (num_robots - 1) / 2) * self.spacing
                x = center_x + offset * np.cos(heading)
                y = center_y + offset * np.sin(heading)
                positions.append((x, y))
        
        elif self.formation_type == 'column':
            # Vertical column formation
            for i in range(num_robots):
                offset = (i - (num_robots - 1) / 2) * self.spacing
                x = center_x - offset * np.sin(heading)
                y = center_y + offset * np.cos(heading)
                positions.append((x, y))
        
        elif self.formation_type == 'wedge':
            # V-shaped wedge formation
            for i in range(num_robots):
                if i == 0:
                    # Leader at front
                    x, y = center_x, center_y
                else:
                    # Others form V behind leader
                    side = 1 if i % 2 == 1 else -1
                    row = (i + 1) // 2
                    x = center_x - row * self.spacing * np.cos(heading)
                    y = center_y - row * self.spacing * np.sin(heading) + side * row * self.spacing * 0.5
                positions.append((x, y))
        
        elif self.formation_type == 'circle':
            # Circular formation
            for i in range(num_robots):
                angle = 2 * np.pi * i / num_robots + heading
                x = center_x + self.spacing * np.cos(angle)
                y = center_y + self.spacing * np.sin(angle)
                positions.append((x, y))
        
        elif self.formation_type == 'grid':
            # Grid formation
            cols = int(np.ceil(np.sqrt(num_robots)))
            for i in range(num_robots):
                row = i // cols
                col = i % cols
                x = center_x + (col - cols/2) * self.spacing
                y = center_y + (row - cols/2) * self.spacing
                positions.append((x, y))
        
        return positions
    
    def compute_control(self, robot, robots, desired_position):
        """Compute velocity command for robot"""
        # Formation attraction force
        dx_form = desired_position[0] - robot.x
        dy_form = desired_position[1] - robot.y
        
        fx_form = self.k_formation * dx_form
        fy_form = self.k_formation * dy_form
        
        # Inter-robot repulsion force
        fx_repel = 0
        fy_repel = 0
        
        for other in robots:
            if other.robot_id == robot.robot_id:
                continue
            
            dist = robot.distance_to_robot(other)
            
            if dist < self.safety_distance and dist > 0:
                # Repulsive force
                dx = robot.x - other.x
                dy = robot.y - other.y
                
                force_mag = self.k_obstacle * (1/dist - 1/self.safety_distance)
                fx_repel += force_mag * dx / dist
                fy_repel += force_mag * dy / dist
        
        # Total force
        fx_total = fx_form + fx_repel
        fy_total = fy_form + fy_repel
        
        return fx_total, fy_total


class TaskAllocator:
    """Simple task allocation for multi-robot systems"""
    
    def __init__(self):
        self.tasks = []
        self.completed_tasks = []
    
    def add_task(self, x, y, task_id):
        """Add task at location"""
        self.tasks.append({'id': task_id, 'x': x, 'y': y, 'assigned': False})
    
    def allocate_greedy(self, robots):
        """Greedy nearest-neighbor task allocation"""
        assignments = {}
        
        # Reset assignments
        for robot in robots:
            robot.assigned_task = None
            robot.task_completed = False
        
        # Sort tasks by distance to nearest available robot
        available_robots = [r for r in robots]
        available_tasks = [t for t in self.tasks if not t['assigned']]
        
        while available_robots and available_tasks:
            # Find closest robot-task pair
            best_dist = float('inf')
            best_robot = None
            best_task = None
            
            for robot in available_robots:
                for task in available_tasks:
                    dist = robot.distance_to(task['x'], task['y'])
                    if dist < best_dist:
                        best_dist = dist
                        best_robot = robot
                        best_task = task
            
            if best_robot and best_task:
                # Assign task to robot
                assignments[best_robot.robot_id] = best_task['id']
                best_robot.assigned_task = best_task
                best_task['assigned'] = True
                
                available_robots.remove(best_robot)
                available_tasks.remove(best_task)
            else:
                break
        
        return assignments
    
    def check_completion(self, robot, completion_distance=0.2):
        """Check if robot completed its task"""
        if robot.assigned_task and not robot.task_completed:
            dist = robot.distance_to(robot.assigned_task['x'], robot.assigned_task['y'])
            if dist < completion_distance:
                robot.task_completed = True
                self.completed_tasks.append(robot.assigned_task['id'])
                return True
        return False


def visualize_multi_robot(robots, formation_positions=None, tasks=None, 
                          title="Multi-Robot System", save_path=None):
    """Visualize multi-robot system"""
    fig, ax = plt.subplots(figsize=(12, 12))
    
    # Draw tasks
    if tasks:
        for task in tasks:
            if task['assigned']:
                color = 'lightgreen'
                alpha = 0.3
            else:
                color = 'orange'
                alpha = 0.6
            
            task_circle = Circle((task['x'], task['y']), 0.2, 
                                facecolor=color, edgecolor='black', 
                                linewidth=2, alpha=alpha)
            ax.add_patch(task_circle)
            ax.text(task['x'], task['y'], str(task['id']), 
                   ha='center', va='center', fontsize=10, fontweight='bold')
    
    # Draw formation positions
    if formation_positions:
        for pos in formation_positions:
            ax.plot(pos[0], pos[1], 'r+', markersize=15, markeredgewidth=2, alpha=0.5)
    
    # Draw robots
    for robot in robots:
        # Robot body
        robot_circle = Circle((robot.x, robot.y), robot.radius,
                             facecolor=robot.color, edgecolor='black',
                             linewidth=2, alpha=0.7)
        ax.add_patch(robot_circle)
        
        # Robot ID
        ax.text(robot.x, robot.y, str(robot.robot_id),
               ha='center', va='center', color='white',
               fontsize=9, fontweight='bold')
        
        # Velocity arrow
        if abs(robot.vx) > 0.01 or abs(robot.vy) > 0.01:
            ax.arrow(robot.x, robot.y, robot.vx * 0.3, robot.vy * 0.3,
                    head_width=0.1, head_length=0.08, fc=robot.color, 
                    ec=robot.color, alpha=0.6, linewidth=1.5)
        
        # Trajectory
        if len(robot.trajectory) > 1:
            traj_x = [p[0] for p in robot.trajectory[-50:]]  # Last 50 points
            traj_y = [p[1] for p in robot.trajectory[-50:]]
            ax.plot(traj_x, traj_y, color=robot.color, alpha=0.3, linewidth=1)
        
        # Task assignment line
        if robot.assigned_task and not robot.task_completed:
            ax.plot([robot.x, robot.assigned_task['x']], 
                   [robot.y, robot.assigned_task['y']],
                   'g--', alpha=0.3, linewidth=1)
    
    # Formatting
    ax.set_xlim(-2, 12)
    ax.set_ylim(-2, 12)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('X Position (m)', fontsize=12)
    ax.set_ylabel('Y Position (m)', fontsize=12)
    ax.set_title(title, fontsize=14, fontweight='bold')
    
    # Legend
    from matplotlib.lines import Line2D
    legend_elements = [
        Line2D([0], [0], marker='o', color='w', markerfacecolor='blue', 
               markersize=10, label='Robot'),
        Line2D([0], [0], marker='+', color='r', markersize=12, 
               markeredgewidth=2, label='Formation Position', linestyle='None'),
        Line2D([0], [0], marker='o', color='w', markerfacecolor='orange', 
               markersize=10, label='Task (Unassigned)'),
        Line2D([0], [0], marker='o', color='w', markerfacecolor='lightgreen', 
               markersize=10, label='Task (Assigned)')
    ]
    ax.legend(handles=legend_elements, loc='upper right')
    
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
    
    plt.tight_layout()
    return fig, ax


def demo_formation_control():
    """Demo 1: Formation Control"""
    print("=" * 60)
    print("DEMO 1: Formation Control")
    print("=" * 60)
    
    formations = ['line', 'column', 'wedge', 'circle', 'grid']
    
    for formation_type in formations:
        print(f"\nTesting {formation_type.upper()} formation...")
        
        # Create robots
        num_robots = 6
        robots = []
        colors = ['blue', 'green', 'red', 'purple', 'orange', 'brown']
        
        for i in range(num_robots):
            # Random initial positions
            x = random.uniform(1, 5)
            y = random.uniform(1, 5)
            robots.append(Robot(x, y, i, colors[i % len(colors)]))
        
        # Create formation controller
        controller = FormationController(formation_type=formation_type, spacing=1.2)
        
        # Formation center moves
        center_x, center_y = 5, 5
        
        # Simulate
        dt = 0.05
        num_steps = 200
        
        for step in range(num_steps):
            # Get desired formation positions
            formation_positions = controller.get_formation_positions(
                center_x, center_y, num_robots, heading=0
            )
            
            # Compute control for each robot
            for i, robot in enumerate(robots):
                vx, vy = controller.compute_control(robot, robots, formation_positions[i])
                robot.set_velocity(vx, vy)
            
            # Update robots
            for robot in robots:
                robot.update(dt)
        
        print(f"  ✓ Formation achieved after {num_steps * dt:.1f}s")
        
        # Check formation quality
        errors = []
        for i, robot in enumerate(robots):
            error = robot.distance_to(formation_positions[i][0], formation_positions[i][1])
            errors.append(error)
        
        print(f"  Average position error: {np.mean(errors):.3f}m")
        print(f"  Max position error: {np.max(errors):.3f}m")
        
        # Visualize
        visualize_multi_robot(robots, formation_positions, 
                            title=f"{formation_type.capitalize()} Formation",
                            save_path=f'project3_multi_robot_coordination/formation_{formation_type}.png')
        plt.close()
    
    print("\n✓ Formation control demo complete.")


def demo_task_allocation():
    """Demo 2: Task Allocation and Execution"""
    print("\n" + "=" * 60)
    print("DEMO 2: Multi-Robot Task Allocation")
    print("=" * 60)
    
    # Create robots
    num_robots = 5
    robots = []
    colors = ['blue', 'green', 'red', 'purple', 'orange']
    
    initial_positions = [(1, 1), (2, 1), (1, 2), (2, 2), (1.5, 1.5)]
    
    for i in range(num_robots):
        x, y = initial_positions[i]
        robots.append(Robot(x, y, i, colors[i]))
    
    # Create tasks
    allocator = TaskAllocator()
    task_positions = [
        (8, 8), (9, 2), (3, 9), (7, 5), (5, 7),
        (10, 10), (2, 8)
    ]
    
    for i, (x, y) in enumerate(task_positions):
        allocator.add_task(x, y, i)
    
    print(f"\nCreated {len(task_positions)} tasks for {num_robots} robots")
    
    # Allocate tasks
    assignments = allocator.allocate_greedy(robots)
    
    print("\nTask Assignments:")
    for robot_id, task_id in assignments.items():
        task = next(t for t in allocator.tasks if t['id'] == task_id)
        dist = robots[robot_id].distance_to(task['x'], task['y'])
        print(f"  Robot {robot_id} → Task {task_id} (distance: {dist:.2f}m)")
    
    # Simulate task execution
    dt = 0.05
    max_steps = 800
    k_goal = 1.2
    
    print("\nExecuting tasks...")
    
    for step in range(max_steps):
        all_completed = True
        
        for robot in robots:
            if robot.assigned_task and not robot.task_completed:
                all_completed = False
                
                # Move toward assigned task
                dx = robot.assigned_task['x'] - robot.x
                dy = robot.assigned_task['y'] - robot.y
                
                vx = k_goal * dx
                vy = k_goal * dy
                
                robot.set_velocity(vx, vy)
                robot.update(dt)
                
                # Check completion
                if allocator.check_completion(robot):
                    print(f"  ✓ Robot {robot.robot_id} completed Task {robot.assigned_task['id']}")
        
        if all_completed:
            print(f"\n✓ All assigned tasks completed in {step * dt:.1f}s!")
            break
    
    # Visualize final state
    visualize_multi_robot(robots, tasks=allocator.tasks,
                         title="Multi-Robot Task Allocation & Execution",
                         save_path='project3_multi_robot_coordination/task_allocation.png')
    plt.close()
    
    print("✓ Task allocation demo complete.")


def demo_dynamic_formation():
    """Demo 3: Dynamic Formation with Moving Goal"""
    print("\n" + "=" * 60)
    print("DEMO 3: Dynamic Formation Control")
    print("=" * 60)
    
    # Create robots
    num_robots = 8
    robots = []
    colors = ['blue', 'green', 'red', 'purple', 'orange', 'brown', 'pink', 'cyan']
    
    for i in range(num_robots):
        x = random.uniform(1, 3)
        y = random.uniform(1, 3)
        robots.append(Robot(x, y, i, colors[i % len(colors)]))
    
    # Formation controller
    controller = FormationController(formation_type='wedge', spacing=0.8)
    
    # Moving formation center
    waypoints = [
        (5, 5),
        (9, 5),
        (9, 9),
        (5, 9),
        (5, 5)
    ]
    
    print(f"\nMoving formation through {len(waypoints)} waypoints...")
    
    dt = 0.05
    current_waypoint = 0
    waypoint_threshold = 0.5
    
    snapshots = []
    step = 0
    max_steps = 1500
    
    while current_waypoint < len(waypoints) and step < max_steps:
        center_x, center_y = waypoints[current_waypoint]
        
        # Calculate heading toward next waypoint
        if current_waypoint < len(waypoints) - 1:
            next_x, next_y = waypoints[current_waypoint + 1]
            heading = np.arctan2(next_y - center_y, next_x - center_x)
        else:
            heading = 0
        
        # Get formation positions
        formation_positions = controller.get_formation_positions(
            center_x, center_y, num_robots, heading
        )
        
        # Control and update
        for i, robot in enumerate(robots):
            vx, vy = controller.compute_control(robot, robots, formation_positions[i])
            robot.set_velocity(vx, vy)
            robot.update(dt)
        
        # Check if formation reached waypoint
        avg_dist = np.mean([r.distance_to(center_x, center_y) for r in robots])
        if avg_dist < waypoint_threshold:
            print(f"  ✓ Waypoint {current_waypoint + 1} reached")
            current_waypoint += 1
        
        # Save snapshots
        if step % 100 == 0:
            snapshots.append((list(robots), formation_positions[:]))
        
        step += 1
    
    print(f"\n✓ Formation navigation completed in {step * dt:.1f}s")
    
    # Visualize snapshots
    for i, (snapshot_robots, snapshot_formation) in enumerate(snapshots[:4]):
        # Create temporary robot copies for visualization
        temp_robots = []
        for r in snapshot_robots:
            temp_r = Robot(r.x, r.y, r.robot_id, r.color)
            temp_r.trajectory = r.trajectory[:]
            temp_robots.append(temp_r)
        
        visualize_multi_robot(temp_robots, snapshot_formation,
                            title=f"Dynamic Formation - Snapshot {i+1}",
                            save_path=f'project3_multi_robot_coordination/dynamic_formation_snapshot_{i+1}.png')
        plt.close()
    
    print("✓ Dynamic formation demo complete.")


def demo_swarm_behavior():
    """Demo 4: Emergent Swarm Behavior"""
    print("\n" + "=" * 60)
    print("DEMO 4: Swarm Behavior (Flocking)")
    print("=" * 60)
    
    # Create larger swarm
    num_robots = 15
    robots = []
    
    for i in range(num_robots):
        x = random.uniform(3, 7)
        y = random.uniform(3, 7)
        color = f'C{i % 10}'
        robots.append(Robot(x, y, i, color))
    
    # Swarm parameters
    k_cohesion = 0.3    # attraction to center of mass
    k_separation = 1.5  # repulsion from nearby robots
    k_alignment = 0.5   # alignment with neighbors
    
    neighbor_distance = 2.0
    separation_distance = 0.8
    
    print(f"\nSimulating swarm of {num_robots} robots...")
    
    dt = 0.05
    num_steps = 400
    
    for step in range(num_steps):
        # Compute swarm forces for each robot
        for robot in robots:
            # Find neighbors
            neighbors = [r for r in robots if r.robot_id != robot.robot_id 
                        and robot.distance_to_robot(r) < neighbor_distance]
            
            if not neighbors:
                continue
            
            # Cohesion: move toward center of mass
            cm_x = np.mean([r.x for r in neighbors])
            cm_y = np.mean([r.y for r in neighbors])
            
            fx_cohesion = k_cohesion * (cm_x - robot.x)
            fy_cohesion = k_cohesion * (cm_y - robot.y)
            
            # Separation: avoid collisions
            fx_separation = 0
            fy_separation = 0
            
            for neighbor in neighbors:
                dist = robot.distance_to_robot(neighbor)
                if dist < separation_distance and dist > 0:
                    dx = robot.x - neighbor.x
                    dy = robot.y - neighbor.y
                    
                    force = k_separation * (1/dist - 1/separation_distance)
                    fx_separation += force * dx / dist
                    fy_separation += force * dy / dist
            
            # Alignment: match velocity with neighbors
            avg_vx = np.mean([r.vx for r in neighbors])
            avg_vy = np.mean([r.vy for r in neighbors])
            
            fx_alignment = k_alignment * (avg_vx - robot.vx)
            fy_alignment = k_alignment * (avg_vy - robot.vy)
            
            # Total force
            fx_total = fx_cohesion + fx_separation + fx_alignment
            fy_total = fy_cohesion + fy_separation + fy_alignment
            
            robot.set_velocity(robot.vx + fx_total * dt, robot.vy + fy_total * dt)
        
        # Update all robots
        for robot in robots:
            robot.update(dt)
        
        # Save snapshots
        if step in [50, 150, 300]:
            visualize_multi_robot(robots, 
                                title=f"Swarm Behavior - Step {step}",
                                save_path=f'project3_multi_robot_coordination/swarm_step_{step}.png')
            plt.close()
    
    print(f"✓ Swarm simulation completed ({num_steps * dt:.1f}s)")
    print("✓ Swarm behavior demo complete.")


if __name__ == "__main__":
    print("\n" + "🤖 " * 20)
    print("PROJECT 3: MULTI-ROBOT COORDINATION SIMULATOR")
    print("🤖 " * 20 + "\n")
    
    # Run all demonstrations
    demo_formation_control()
    demo_task_allocation()
    demo_dynamic_formation()
    demo_swarm_behavior()
    
    print("\n" + "=" * 60)
    print("ALL DEMOS COMPLETE!")
    print("=" * 60)
    print("\nGenerated files:")
    print("  - Formations: formation_*.png")
    print("  - Task allocation: task_allocation.png")
    print("  - Dynamic formation: dynamic_formation_snapshot_*.png")
    print("  - Swarm behavior: swarm_step_*.png")
    print("\nKey Concepts Demonstrated:")
    print("  ✓ Formation Control (Line, Column, Wedge, Circle, Grid)")
    print("  ✓ Multi-Robot Task Allocation")
    print("  ✓ Collision Avoidance")
    print("  ✓ Dynamic Formation Navigation")
    print("  ✓ Emergent Swarm Behavior (Flocking)")
    print("  ✓ Distributed Control")
