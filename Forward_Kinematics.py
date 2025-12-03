import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

class RobotArmFK:
    """
    4-DOF Robot Arm Forward Kinematics Calculator (Z-Y-X-Y axes)
    
    CRITICAL ASSUMPTION: The Base Joint (J1) rotates around the Z-axis (Yaw) 
    to ensure the robot can reach a full 3D workspace and follows the standard 
    kinematic configuration for articulated robots.
    """
    def __init__(self, link_length=1.0):
        self.L = link_length

    def get_rotation_matrix(self, axis, theta):
        """Returns a 4x4 homogeneous rotation matrix."""
        c = np.cos(theta)
        s = np.sin(theta)
        
        if axis == 'x':
            R = np.array([
                [1, 0, 0, 0],
                [0, c, -s, 0],
                [0, s, c, 0],
                [0, 0, 0, 1]
            ])
        elif axis == 'y':
            R = np.array([
                [c, 0, s, 0],
                [0, 1, 0, 0],
                [-s, 0, c, 0],
                [0, 0, 0, 1]
            ])
        elif axis == 'z':
            R = np.array([
                [c, -s, 0, 0],
                [s, c, 0, 0],
                [0, 0, 1, 0],
                [0, 0, 0, 1]
            ])
        else:
            R = np.eye(4)
            
        return R

    def get_translation_matrix(self, x, y, z):
        """Returns a 4x4 homogeneous translation matrix."""
        T = np.eye(4)
        T[:3, 3] = [x, y, z]
        return T

    def forward_kinematics(self, joints):
        """
        Calculates the forward kinematics for the current joint configuration.
        Input: List of joint angles [j1, j2, j3, j4] in RADIANS.
        Output: (end_effector_pos, all_joint_positions)
        """
        j1, j2, j3, j4 = joints
        
        T = np.eye(4)
        positions = [T[:3, 3]] # Base position (0,0,0)
        
        # J1 (Base) - Rotation around Z-axis (Yaw)
        # ASSUMPTION: This is a Yaw joint to achieve a 3D workspace.
        R1 = self.get_rotation_matrix('z', j1)
        Trans1 = self.get_translation_matrix(0, 0, self.L)
        T = T @ R1 @ Trans1
        positions.append(T[:3, 3]) # Position of J2
        
        # J2 - Rotation around Y-axis (Pitch) - Perpendicular to J1(Z)
        R2 = self.get_rotation_matrix('y', j2)
        Trans2 = self.get_translation_matrix(0, 0, self.L)
        T = T @ R2 @ Trans2
        positions.append(T[:3, 3]) # Position of J3
        
        # J3 - Rotation around X-axis (Roll) - Perpendicular to J2(Y)
        R3 = self.get_rotation_matrix('x', j3)
        Trans3 = self.get_translation_matrix(0, 0, self.L)
        T = T @ R3 @ Trans3
        positions.append(T[:3, 3]) # Position of J4
        
        # J4 (End Effector) - Rotation around Y-axis (Pitch) - Perpendicular to J3(X)
        R4 = self.get_rotation_matrix('y', j4)
        Trans4 = self.get_translation_matrix(0, 0, self.L)
        T = T @ R4 @ Trans4
        positions.append(T[:3, 3]) # Position of End Effector

        end_effector_pos = T[:3, 3]
        
        return end_effector_pos, positions

    def visualize(self, joints_rad):
        """Visualizes the robot arm in 3D."""
        end_pos, positions = self.forward_kinematics(joints_rad)
        
        positions = np.array(positions)
        xs = positions[:, 0]
        ys = positions[:, 1]
        zs = positions[:, 2]

        # Setup the plot
        fig = plt.figure(figsize=(8, 8))
        ax = fig.add_subplot(111, projection='3d')

        # Plot the links and joints
        ax.plot(xs, ys, zs, 'o-', linewidth=4, markersize=8, color='#0077b6', label='Robot Links')
        
        # Highlight End Effector
        ax.scatter(xs[-1], ys[-1], zs[-1], color='red', s=150, marker='D', label='End Effector')
        
        # Draw Base
        ax.scatter(0, 0, 0, color='black', s=100, marker='s', label='Base')

        # Set constant axis limits 
        limit = self.L * 4.2
        ax.set_xlim(-limit, limit)
        ax.set_ylim(-limit, limit)
        ax.set_zlim(0, limit)
        
        ax.set_xlabel('X (m)', fontsize=12)
        ax.set_ylabel('Y (m)', fontsize=12)
        ax.set_zlabel('Z (m)', fontsize=12)
        
        # Convert radians back to degrees for the title
        joints_deg = [int(np.degrees(j)) for j in joints_rad]
        ax.set_title(
            f'Robot Configuration (Interactive)\nJ1/J2/J3/J4 (deg): {joints_deg[0]}/{joints_deg[1]}/{joints_deg[2]}/{joints_deg[3]}', 
            fontsize=14
        )
        
        # Print FK result
        print("\n--- Forward Kinematics Result ---")
        print(f"Joint Angles (Deg): {joints_deg}")
        print(f"End Effector Position (x,y,z): {np.round(end_pos, 3)} meters")
        print("---------------------------------")
        
        plt.show()

# --- Main Interactive Loop ---
if __name__ == "__main__":
    robot = RobotArmFK(link_length=1.0)
    
    print("--- 4-DOF Robot Arm Kinematics Calculator ---")
    print("AXIS ASSUMPTION: J1 (Base) is a YAW joint rotating around the Z-axis.")
    print("Joint Axes Sequence: J1(Z) -> J2(Y) -> J3(X) -> J4(Y)")
    print("Enter joint angles in DEGREES. Enter 'q' to quit.")
    
    # Start with a default, visible configuration
    current_joints_deg = [0, 0, 0, 0]

    while True:
        try:
            print(f"\nCurrent Angles (Deg): J1={current_joints_deg[0]}, J2={current_joints_deg[1]}, J3={current_joints_deg[2]}, J4={current_joints_deg[3]}")
            
            j1_input = input("Enter J1 (Base/Yaw) angle in degrees: ")
            if j1_input.lower() == 'q': break
            j1 = float(j1_input)
            
            j2_input = input("Enter J2 (Shoulder/Pitch) angle in degrees: ")
            if j2_input.lower() == 'q': break
            j2 = float(j2_input)
            
            j3_input = input("Enter J3 (Elbow/Roll) angle in degrees: ")
            if j3_input.lower() == 'q': break
            j3 = float(j3_input)
            
            j4_input = input("Enter J4 (Wrist/Pitch) angle in degrees: ")
            if j4_input.lower() == 'q': break
            j4 = float(j4_input)
            
            current_joints_deg = [j1, j2, j3, j4]
            
            # Convert degrees to radians for calculation
            joints_rad = np.radians(current_joints_deg)
            
            # Visualize the new configuration
            robot.visualize(joints_rad)

        except ValueError:
            print("Invalid input. Please enter a numerical value or 'q' to quit.")
        except Exception as e:
            print(f"An unexpected error occurred: {e}")
            break
            
    print("Kinematics simulation ended.")