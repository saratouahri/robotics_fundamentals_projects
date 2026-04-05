

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle
import time


class RobotArm3DOF:
    """3-DOF planar robot arm with forward and inverse kinematics"""
    
    def __init__(self, link1_length=1.0, link2_length=0.8, link3_length=0.6):
        self.L1 = link1_length
        self.L2 = link2_length
        self.L3 = link3_length
        
        # Joint angles (radians)
        self.theta1 = 0.0
        self.theta2 = 0.0
        self.theta3 = 0.0
        
        # Joint limits (radians)
        self.joint_limits = {
            'theta1': (-np.pi, np.pi),
            'theta2': (-np.pi/2, np.pi/2),
            'theta3': (-np.pi/2, np.pi/2)
        }
    
    def forward_kinematics(self, theta1=None, theta2=None, theta3=None):
        """
        Calculate end-effector position given joint angles
        Returns: (x, y) position and list of all joint positions
        """
        if theta1 is None: theta1 = self.theta1
        if theta2 is None: theta2 = self.theta2
        if theta3 is None: theta3 = self.theta3
        
        # Base position
        x0, y0 = 0, 0
        
        # Joint 1 position
        x1 = self.L1 * np.cos(theta1)
        y1 = self.L1 * np.sin(theta1)
        
        # Joint 2 position
        x2 = x1 + self.L2 * np.cos(theta1 + theta2)
        y2 = y1 + self.L2 * np.sin(theta1 + theta2)
        
        # End effector position (Joint 3)
        x3 = x2 + self.L3 * np.cos(theta1 + theta2 + theta3)
        y3 = y2 + self.L3 * np.sin(theta1 + theta2 + theta3)
        
        positions = [(x0, y0), (x1, y1), (x2, y2), (x3, y3)]
        
        return (x3, y3), positions
    
    def inverse_kinematics(self, target_x, target_y, elbow_up=True):
        """
        Calculate joint angles to reach target position
        Uses geometric inverse kinematics for 2-link solution + simple approach for 3rd link
        Returns: (theta1, theta2, theta3) or None if unreachable
        """
        # Simplify to 2-link problem by treating last two links as single effective link
        # pointing toward target
        r = np.sqrt(target_x**2 + target_y**2)
        
        # Check if target is reachable
        L_max = self.L1 + self.L2 + self.L3
        L_min = abs(self.L1 - self.L2 - self.L3)
        
        if r > L_max or r < L_min:
            print(f"Target unreachable: distance {r:.2f}, range [{L_min:.2f}, {L_max:.2f}]")
            return None
        
        # For simplicity, assume we want the end effector to point horizontally
        # Adjust target to account for last link
        adjusted_r = r - self.L3
        
        if adjusted_r < 0:
            adjusted_r = abs(adjusted_r)
        
        # Calculate for 2-link system
        target_angle = np.arctan2(target_y, target_x)
        
        # Cosine law for theta2
        cos_theta2 = (adjusted_r**2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
        
        if abs(cos_theta2) > 1:
            # Try full reach
            cos_theta2 = np.clip(cos_theta2, -1, 1)
        
        theta2 = np.arccos(cos_theta2) if elbow_up else -np.arccos(cos_theta2)
        
        # Calculate theta1
        k1 = self.L1 + self.L2 * np.cos(theta2)
        k2 = self.L2 * np.sin(theta2)
        
        theta1 = target_angle - np.arctan2(k2, k1)
        
        # theta3 to keep end effector horizontal
        theta3 = -theta2
        
        # Apply joint limits
        theta1 = np.clip(theta1, *self.joint_limits['theta1'])
        theta2 = np.clip(theta2, *self.joint_limits['theta2'])
        theta3 = np.clip(theta3, *self.joint_limits['theta3'])
        
        return (theta1, theta2, theta3)
    
    def set_joint_angles(self, theta1, theta2, theta3):
        """Set joint angles with limit checking"""
        self.theta1 = np.clip(theta1, *self.joint_limits['theta1'])
        self.theta2 = np.clip(theta2, *self.joint_limits['theta2'])
        self.theta3 = np.clip(theta3, *self.joint_limits['theta3'])
    
    def compute_workspace(self, num_samples=1000):
        """Compute reachable workspace by sampling joint angles"""
        workspace_points = []
        
        theta1_samples = np.linspace(*self.joint_limits['theta1'], 30)
        theta2_samples = np.linspace(*self.joint_limits['theta2'], 30)
        theta3_samples = np.linspace(*self.joint_limits['theta3'], 30)
        
        for t1 in theta1_samples:
            for t2 in theta2_samples:
                for t3 in theta3_samples:
                    pos, _ = self.forward_kinematics(t1, t2, t3)
                    workspace_points.append(pos)
        
        return np.array(workspace_points)


def visualize_robot_arm(arm, target=None, save_path=None):
    """Visualize robot arm configuration"""
    fig, ax = plt.subplots(figsize=(10, 10))
    
    # Get current position
    end_pos, joint_positions = arm.forward_kinematics()
    
    # Extract x and y coordinates
    x_coords = [pos[0] for pos in joint_positions]
    y_coords = [pos[1] for pos in joint_positions]
    
    # Plot links
    ax.plot(x_coords, y_coords, 'b-', linewidth=3, label='Robot Arm')
    
    # Plot joints
    ax.plot(x_coords[:-1], y_coords[:-1], 'ro', markersize=12, label='Joints')
    
    # Plot end effector
    ax.plot(x_coords[-1], y_coords[-1], 'g*', markersize=20, label='End Effector')
    
    # Plot target if provided
    if target is not None:
        ax.plot(target[0], target[1], 'rx', markersize=15, markeredgewidth=3, label='Target')
        # Draw circle around target
        circle = Circle(target, 0.05, fill=False, color='r', linestyle='--')
        ax.add_patch(circle)
    
    # Plot workspace boundary (approximate)
    L_max = arm.L1 + arm.L2 + arm.L3
    workspace_circle = Circle((0, 0), L_max, fill=False, color='gray', linestyle=':', alpha=0.3)
    ax.add_patch(workspace_circle)
    
    # Formatting
    ax.set_xlim(-L_max - 0.5, L_max + 0.5)
    ax.set_ylim(-L_max - 0.5, L_max + 0.5)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right')
    ax.set_xlabel('X Position (m)')
    ax.set_ylabel('Y Position (m)')
    ax.set_title(f'3-DOF Robot Arm\nθ1={np.degrees(arm.theta1):.1f}°, θ2={np.degrees(arm.theta2):.1f}°, θ3={np.degrees(arm.theta3):.1f}°')
    
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
    
    plt.tight_layout()
    return fig, ax


def demonstrate_forward_kinematics():
    """Demo 1: Forward Kinematics"""
    print("=" * 60)
    print("DEMO 1: Forward Kinematics")
    print("=" * 60)
    
    arm = RobotArm3DOF()
    
    # Test different configurations
    configurations = [
        (0, 0, 0, "Home Position"),
        (np.pi/4, np.pi/6, -np.pi/6, "Configuration 1"),
        (np.pi/2, -np.pi/4, np.pi/4, "Configuration 2"),
        (-np.pi/3, np.pi/3, 0, "Configuration 3")
    ]
    
    for theta1, theta2, theta3, name in configurations:
        arm.set_joint_angles(theta1, theta2, theta3)
        end_pos, _ = arm.forward_kinematics()
        
        print(f"\n{name}:")
        print(f"  Joint Angles: θ1={np.degrees(theta1):.1f}°, θ2={np.degrees(theta2):.1f}°, θ3={np.degrees(theta3):.1f}°")
        print(f"  End Effector Position: x={end_pos[0]:.3f}m, y={end_pos[1]:.3f}m")
        
        visualize_robot_arm(arm, save_path=f'project1_robot_arm_kinematics/fk_{name.replace(" ", "_").lower()}.png')
        plt.close()
    
    print("\n✓ Forward kinematics demo complete. Plots saved.")


def demonstrate_inverse_kinematics():
    """Demo 2: Inverse Kinematics"""
    print("\n" + "=" * 60)
    print("DEMO 2: Inverse Kinematics")
    print("=" * 60)
    
    arm = RobotArm3DOF()
    
    # Test targets
    targets = [
        (1.5, 1.0, "Target 1"),
        (0.5, 1.5, "Target 2"),
        (2.0, 0.5, "Target 3"),
        (-1.0, 1.0, "Target 4")
    ]
    
    for target_x, target_y, name in targets:
        print(f"\n{name}: ({target_x:.2f}, {target_y:.2f})")
        
        # Calculate IK
        result = arm.inverse_kinematics(target_x, target_y)
        
        if result is None:
            print("  ✗ Target unreachable!")
            continue
        
        theta1, theta2, theta3 = result
        arm.set_joint_angles(theta1, theta2, theta3)
        
        # Verify with FK
        end_pos, _ = arm.forward_kinematics()
        error = np.sqrt((end_pos[0] - target_x)**2 + (end_pos[1] - target_y)**2)
        
        print(f"  Solution: θ1={np.degrees(theta1):.1f}°, θ2={np.degrees(theta2):.1f}°, θ3={np.degrees(theta3):.1f}°")
        print(f"  Achieved Position: ({end_pos[0]:.3f}, {end_pos[1]:.3f})")
        print(f"  Position Error: {error:.4f}m")
        
        visualize_robot_arm(arm, target=(target_x, target_y), 
                           save_path=f'project1_robot_arm_kinematics/ik_{name.replace(" ", "_").lower()}.png')
        plt.close()
    
    print("\n✓ Inverse kinematics demo complete. Plots saved.")


def demonstrate_trajectory_following():
    """Demo 3: Trajectory Following"""
    print("\n" + "=" * 60)
    print("DEMO 3: Circular Trajectory Following")
    print("=" * 60)
    
    arm = RobotArm3DOF()
    
    # Generate circular trajectory
    center = (1.2, 0.8)
    radius = 0.4
    num_points = 50
    
    angles = np.linspace(0, 2*np.pi, num_points)
    trajectory = [(center[0] + radius * np.cos(a), 
                   center[1] + radius * np.sin(a)) for a in angles]
    
    print(f"Following circular path: center=({center[0]}, {center[1]}), radius={radius}")
    
    # Follow trajectory
    configurations = []
    for i, (tx, ty) in enumerate(trajectory):
        result = arm.inverse_kinematics(tx, ty)
        if result:
            configurations.append(result)
        
        if i % 10 == 0:
            print(f"  Point {i}/{num_points}: target=({tx:.2f}, {ty:.2f})")
    
    print(f"\n✓ Computed {len(configurations)}/{num_points} configurations")
    
    # Visualize some keyframes
    keyframes = [0, len(configurations)//4, len(configurations)//2, 3*len(configurations)//4]
    
    for idx in keyframes:
        if idx < len(configurations):
            theta1, theta2, theta3 = configurations[idx]
            arm.set_joint_angles(theta1, theta2, theta3)
            
            # Plot trajectory
            fig, ax = visualize_robot_arm(arm)
            traj_x = [p[0] for p in trajectory]
            traj_y = [p[1] for p in trajectory]
            ax.plot(traj_x, traj_y, 'g--', alpha=0.5, linewidth=2, label='Desired Trajectory')
            ax.legend(loc='upper right')
            plt.savefig(f'project1_robot_arm_kinematics/trajectory_frame_{idx}.png', 
                       dpi=150, bbox_inches='tight')
            plt.close()
    
    print("✓ Trajectory demo complete. Keyframes saved.")


def visualize_workspace():
    """Demo 4: Workspace Visualization"""
    print("\n" + "=" * 60)
    print("DEMO 4: Workspace Computation")
    print("=" * 60)
    
    arm = RobotArm3DOF()
    
    print("Computing reachable workspace (this may take a moment)...")
    workspace = arm.compute_workspace()
    
    print(f"✓ Computed {len(workspace)} reachable points")
    
    # Plot workspace
    fig, ax = plt.subplots(figsize=(10, 10))
    
    ax.scatter(workspace[:, 0], workspace[:, 1], c='blue', alpha=0.1, s=1)
    ax.plot(0, 0, 'ko', markersize=10, label='Base')
    
    L_max = arm.L1 + arm.L2 + arm.L3
    ax.set_xlim(-L_max - 0.5, L_max + 0.5)
    ax.set_ylim(-L_max - 0.5, L_max + 0.5)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.legend()
    ax.set_xlabel('X Position (m)')
    ax.set_ylabel('Y Position (m)')
    ax.set_title('Robot Arm Reachable Workspace')
    
    plt.savefig('project1_robot_arm_kinematics/workspace.png', 
                dpi=150, bbox_inches='tight')
    plt.close()
    
    print("✓ Workspace visualization saved.")


if __name__ == "__main__":
    print("\n" + "🤖 " * 20)
    print("PROJECT 1: 3-DOF ROBOT ARM KINEMATICS SIMULATOR")
    print("🤖 " * 20 + "\n")
    
    # Run all demonstrations
    demonstrate_forward_kinematics()
    demonstrate_inverse_kinematics()
    demonstrate_trajectory_following()
    visualize_workspace()
    
    print("\n" + "=" * 60)
    print("ALL DEMOS COMPLETE!")
    print("=" * 60)
    print("\nGenerated files:")
    print("  - Forward Kinematics plots: fk_*.png")
    print("  - Inverse Kinematics plots: ik_*.png")
    print("  - Trajectory frames: trajectory_frame_*.png")
    print("  - Workspace visualization: workspace.png")
    print("\nKey Concepts Demonstrated:")
    print("  ✓ Forward Kinematics (joint angles → position)")
    print("  ✓ Inverse Kinematics (position → joint angles)")
    print("  ✓ Trajectory Planning")
    print("  ✓ Workspace Analysis")
    print("  ✓ Joint Limits & Constraints")
