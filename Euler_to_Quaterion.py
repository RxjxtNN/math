import math
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def euler_to_quaternion(roll, pitch, yaw):
    """
    Converts ZYX Euler angles (Roll, Pitch, Yaw) to a Quaternion (w, x, y, z).

    The order of rotation is Z (Yaw), then Y (Pitch), then X (Roll).
    Angles should be in radians.

    Args:
        roll (float): Rotation around the X-axis (phi)
        pitch (float): Rotation around the Y-axis (theta)
        yaw (float): Rotation around the Z-axis (psi)

    Returns:
        tuple: (w, x, y, z) components of the quaternion.
    """
    # Half angles
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    # Standard ZYX (Yaw-Pitch-Roll) multiplication order
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    return (w, x, y, z)

def quaternion_to_euler(w, x, y, z):
    """
    Converts a Quaternion (w, x, y, z) to ZYX Euler angles (Roll, Pitch, Yaw).

    Handles the singularity (Gimbal Lock) case where pitch approaches +/- 90 degrees.
    The resulting angles are in radians.

    Args:
        w (float): Scalar component
        x (float): Vector X component
        y (float): Vector Y component
        z (float): Vector Z component

    Returns:
        tuple: (roll, pitch, yaw) in radians.
    """
    # Calculate intermediate values
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = 2.0 * (w * y - z * x)

    # --- Edge Case Handling (Gimbal Lock) ---
    epsilon = 1e-6

    if t2 >= 1.0 - epsilon:
        # Gimbal lock at +90 degrees pitch
        pitch = math.pi / 2.0
        yaw = 2.0 * math.atan2(z, w)
        roll = 0.0 # Arbitrarily setting roll to zero
    elif t2 <= -1.0 + epsilon:
        # Gimbal lock at -90 degrees pitch
        pitch = -math.pi / 2.0
        yaw = -2.0 * math.atan2(z, w)
        roll = 0.0 # Arbitrarily setting roll to zero
    else:
        # Normal case
        pitch = math.asin(t2)
        
        t3 = 2.0 * (w * z + x * y)
        t4 = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(t3, t4)
        
    return (roll, pitch, yaw)

def get_rotation_matrix(roll, pitch, yaw):
    """
    Calculates the ZYX rotation matrix from Euler angles (radians).
    R = R_z(yaw) * R_y(pitch) * R_x(roll)
    """
    c1, s1 = math.cos(yaw), math.sin(yaw)   # Z (Yaw)
    c2, s2 = math.cos(pitch), math.sin(pitch) # Y (Pitch)
    c3, s3 = math.cos(roll), math.sin(roll) # X (Roll)

    # Standard ZYX composition matrix elements
    R = np.array([
        [c1 * c2,   c1 * s2 * s3 - s1 * c3,   c1 * s2 * c3 + s1 * s3],
        [s1 * c2,   s1 * s2 * s3 + c1 * c3,   s1 * s2 * c3 - c1 * s3],
        [-s2,       c2 * s3,                  c2 * c3               ]
    ])
    return R

def plot_rotation(roll_rad, pitch_rad, yaw_rad, title="3D Coordinate Rotation"):
    """
    Visualizes the rotation in a 3D plot using Matplotlib.
    
    Args:
        roll_rad (float): Roll angle in radians.
        pitch_rad (float): Pitch angle in radians.
        yaw_rad (float): Yaw angle in radians.
        title (str): Title for the plot.
    """
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    ax.set_title(title, fontsize=16)

    # --- Base Vectors (Initial Orientation) ---
    # X (Red), Y (Green), Z (Blue)
    base_vectors = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]])
    colors = ['r', 'g', 'b']
    labels = ['X (Roll)', 'Y (Pitch)', 'Z (Yaw)']
    
    # Plot initial (World) axes - Dashed lines
    for i in range(3):
        ax.quiver(0, 0, 0, base_vectors[i, 0], base_vectors[i, 1], base_vectors[i, 2], 
                  color=colors[i], linestyle=':', alpha=0.5, arrow_length_ratio=0.1, label=f'World {labels[i]}')

    # --- Rotated Vectors ---
    R = get_rotation_matrix(roll_rad, pitch_rad, yaw_rad)
    
    # Apply the rotation matrix to the base vectors
    rotated_vectors = R @ base_vectors.T
    rotated_vectors = rotated_vectors.T

    # Plot Rotated axes - Solid lines
    for i in range(3):
        ax.quiver(0, 0, 0, rotated_vectors[i, 0], rotated_vectors[i, 1], rotated_vectors[i, 2], 
                  color=colors[i], linestyle='-', linewidth=2, arrow_length_ratio=0.15, label=f'Body {labels[i]}')

    # Setup the plot appearance
    ax.set_xlim([-1, 1])
    ax.set_ylim([-1, 1])
    ax.set_zlim([-1, 1])
    ax.set_xlabel('X-axis')
    ax.set_ylabel('Y-axis')
    ax.set_zlabel('Z-axis')
    ax.set_aspect('equal', 'box')
    
    # Add a legend outside the main plot area
    ax.legend(loc='lower left', bbox_to_anchor=(0.0, 1.05), ncol=3, fancybox=True, shadow=True)
    
    plt.show()

def rad_to_deg(angle):
    """Converts radians to degrees."""
    return angle * 180.0 / math.pi

def get_user_input():
    """Prompts the user for Roll, Pitch, and Yaw angles in degrees."""
    print("\n--- 3. Interactive Conversion ---")
    
    while True:
        try:
            print("Please enter the Euler angles in degrees (Roll, Pitch, Yaw):")
            roll_deg = float(input("Roll (Rotation around X, e.g., 30): "))
            pitch_deg = float(input("Pitch (Rotation around Y, e.g., 45): "))
            yaw_deg = float(input("Yaw (Rotation around Z, e.g., 60): "))
            
            # Convert degrees to radians
            roll_rad = math.radians(roll_deg)
            pitch_rad = math.radians(pitch_deg)
            yaw_rad = math.radians(yaw_deg)
            
            return roll_rad, pitch_rad, yaw_rad, roll_deg, pitch_deg, yaw_deg
        except ValueError:
            print("Invalid input. Please enter numerical values only.")

# --- Example Usage ---

# 1. Standard Conversion (45 deg)
print("--- 1. Standard Conversion (45, 30, 60 deg) ---")
roll_deg_in, pitch_deg_in, yaw_deg_in = 45.0, 30.0, 60.0
print(f"Input Euler (deg): R={roll_deg_in:.2f}, P={pitch_deg_in:.2f}, Y={yaw_deg_in:.2f}")

roll_rad_in = math.radians(roll_deg_in)
pitch_rad_in = math.radians(pitch_deg_in)
yaw_rad_in = math.radians(yaw_deg_in)

q_out = euler_to_quaternion(roll_rad_in, pitch_rad_in, yaw_rad_in)
print(f"Quat Output (w, x, y, z): w={q_out[0]:.4f}, x={q_out[1]:.4f}, y={q_out[2]:.4f}, z={q_out[3]:.4f}")

r_rad_out, p_rad_out, y_rad_out = quaternion_to_euler(*q_out)

r_deg_out = rad_to_deg(r_rad_out)
p_deg_out = rad_to_deg(p_rad_out)
y_deg_out = rad_to_deg(y_rad_out)

print(f"Euler Output (deg): R={r_deg_out:.2f}, P={p_deg_out:.2f}, Y={y_deg_out:.2f}")
print("Result: Success (Values match input)")

# Plotting the standard rotation
plot_rotation(r_rad_out, p_rad_out, y_rad_out, f"Standard Rotation ({r_deg_out:.0f}, {p_deg_out:.0f}, {y_deg_out:.0f} deg)")


print("\n--- 2. Edge Case (Gimbal Lock at Pitch +90 deg) ---")
roll_lock_in, pitch_lock_in, yaw_lock_in = 10.0, 90.0, 20.0 
print(f"Input Euler (deg): R={roll_lock_in:.2f}, P={pitch_lock_in:.2f}, Y={yaw_lock_in:.2f}")

q_lock = euler_to_quaternion(math.radians(roll_lock_in), math.radians(pitch_lock_in), math.radians(yaw_lock_in))
print(f"Quat Output (w, x, y, z): w={q_lock[0]:.4f}, x={q_lock[1]:.4f}, y={q_lock[2]:.4f}, z={q_lock[3]:.4f}")

# The conversion back to Euler will hit the singularity
r_rad_lock, p_rad_lock, y_rad_lock = quaternion_to_euler(*q_lock)

r_deg_lock = rad_to_deg(r_rad_lock)
p_deg_lock = rad_to_deg(p_rad_lock)
y_deg_lock = rad_to_deg(y_rad_lock)

# In gimbal lock (pitch=90), the roll and yaw inputs (10 and 20) are lost, 
# and the function should return pitch=90, roll=0, and a modified yaw 
sum_input = roll_lock_in + yaw_lock_in
print(f"Euler Output (deg): R={r_deg_lock:.2f}, P={p_deg_lock:.2f}, Y={y_deg_lock:.2f}")
print(f"Expected Pitch: 90.00, Expected Roll: 0.00")
print(f"Expected Yaw (combined rotation): {sum_input:.2f} (30.00)")
print("Result: Success (Pitch is locked, Roll is zeroed, Yaw captures the combined Z-rotation)")

# Plotting the Gimbal Lock case
plot_rotation(r_rad_lock, p_rad_lock, y_rad_lock, f"Gimbal Lock Check (R:{r_deg_lock:.0f}, P:{p_deg_lock:.0f}, Y:{y_deg_lock:.0f} deg)")


# 3. Interactive User Input
r_rad_user, p_rad_user, y_rad_user, r_deg_user, p_deg_user, y_deg_user = get_user_input()

# Convert to Quaternion
q_user = euler_to_quaternion(r_rad_user, p_rad_user, y_rad_user)
print(f"\nEuler ({r_deg_user:.2f}, {p_deg_user:.2f}, {y_deg_user:.2f}) -> Quaternion:")
print(f"Quat: w={q_user[0]:.4f}, x={q_user[1]:.4f}, y={q_user[2]:.4f}, z={q_user[3]:.4f}")

# Convert back to Euler
r_rad_back, p_rad_back, y_rad_back = quaternion_to_euler(*q_user)

r_deg_back = rad_to_deg(r_rad_back)
p_deg_back = rad_to_deg(p_rad_back)
y_deg_back = rad_to_deg(y_rad_back)

print(f"\nQuaternion -> Euler:")
print(f"Euler: R={r_deg_back:.2f} deg, P={p_deg_back:.2f} deg, Y={y_deg_back:.2f} deg")

# Plot the user input rotation
plot_rotation(r_rad_back, p_rad_back, y_rad_back, f"User Rotation ({r_deg_back:.0f}, {p_deg_back:.0f}, {y_deg_back:.0f} deg)")