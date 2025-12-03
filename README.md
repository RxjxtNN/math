# Math & Robotics Scripts

Hey! This repo contains a couple of Python scripts I wrote for some robotics calculations. They're mainly for visualizing forward kinematics and playing around with Euler angles and Quaternions.

## Getting Started

You'll need Python installed. It's best to run these in a virtual environment so you don't mess up your global packages.

1.  **Set up a venv:**
    ```bash
    python -m venv venv
    .\venv\Scripts\activate
    ```

2.  **Install dependencies:**
    We just need `numpy` for the math and `matplotlib` for the plots.
    ```bash
    pip install numpy matplotlib
    ```

## What's in here?

### 1. Robot Arm Forward Kinematics (`Forward_Kinematics.py`)
This script calculates the position of the end-effector for a 4-DOF robot arm.
-   **How to run:** `python Forward_Kinematics.py`
-   It's interactive! You can enter joint angles (in degrees) and it'll show you a 3D plot of the arm.
-   Type `q` to quit the loop.

### 2. Euler <-> Quaternion Converter (`euler_to_quaterion.py`)
A handy tool to convert between Euler angles (Roll, Pitch, Yaw) and Quaternions.
-   **How to run:** `python euler_to_quaterion.py`
-   It runs through some standard examples and edge cases (like Gimbal lock).
-   At the end, it asks for your input to try out your own angles.

## Notes
-   The robot arm assumes a specific joint configuration (Z-Y-X-Y). Check the code comments if your robot is different.
-   The Euler converter uses the ZYX rotation order.

Enjoy!
