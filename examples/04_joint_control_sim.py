#!/usr/bin/env python3
"""
Example 04: Joint Control (Simulation)
Direct joint angle control and reading joint states
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
import numpy as np
from xarm_controller import ArmController

arm = ArmController(mode='sim')
print(f"Visualizer: {arm.viz_url}\n")

input("Press Enter to start joint control demo...")

# ==================== Read Joint State ====================
print("\n--- Current Joint State ---")
joints = arm.get_joint_positions()
print(f"Joint positions (rad): {np.round(joints, 3)}")
print(f"Joint positions (deg): {np.round(np.degrees(joints), 1)}")

# ==================== Direct Joint Control ====================
print("\n--- Direct Joint Control ---")

# Define some joint configurations (in degrees for readability)
configurations = [
    ([0, 0, 0, 0, 0], "Home"),
    ([45, 0, 0, 0, 0], "Base rotated 45°"),
    ([0, 30, -30, 0, 0], "Shoulder up, elbow down"),
    ([-45, 20, -40, 30, 0], "Complex pose"),
    ([0, 45, -90, 45, 0], "Folded"),
]

for joints_deg, name in configurations:
    print(f"\nMoving to: {name}")
    print(f"  Target (deg): {joints_deg}")
    
    # Convert to radians
    joints_rad = np.radians(joints_deg)
    
    # Move to configuration
    arm.move_joints(joints_rad, speed=0.5)
    
    # Read back actual position
    actual = arm.get_joint_positions()
    print(f"  Actual (deg): {np.round(np.degrees(actual), 1)}")
    
    # Show end-effector position
    ee_pos = arm.get_ee_position()
    print(f"  EE position: [{ee_pos[0]:.3f}, {ee_pos[1]:.3f}, {ee_pos[2]:.3f}]")
    
    time.sleep(1)

# ==================== Incremental Joint Motion ====================
print("\n--- Incremental Joint Motion ---")
print("Sweeping base joint...")

arm.home()
time.sleep(0.5)

# Sweep base joint from -60 to +60 degrees
for angle in range(-60, 61, 10):
    joints = arm.get_joint_positions()
    joints[0] = np.radians(angle)
    arm.move_joints(joints, speed=0.8)
    time.sleep(0.1)

# Return to center
joints[0] = 0
arm.move_joints(joints, speed=0.5)
time.sleep(0.5)

# ==================== Home ====================
print("\nGoing home...")
arm.home()

print("\n✓ Joint control demo complete!")
input("Press Enter to exit...")
