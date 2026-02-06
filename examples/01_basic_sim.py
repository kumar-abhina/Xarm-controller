#!/usr/bin/env python3
"""
Example 01: Basic Simulation
Simple movements in simulation mode with visualization
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
from xarm_controller import ArmController

# Create controller in simulation mode
arm = ArmController(mode='sim')

print(f"Visualizer URL: {arm.viz_url}")
print("Open the URL in your browser to see the robot\n")

# Get current state
print(f"Initial EE position: {arm.get_ee_position()}")
print(f"Initial joints: {arm.get_joint_positions()}")

input("Press Enter to start...")

# Move to different positions
print("\n--- Moving to positions ---")

positions = [
    (0.15, 0.0, 0.12, "Front center"),
    (0.12, 0.05, 0.10, "Left"),
    (0.12, -0.05, 0.10, "Right"),
    (0.10, 0.0, 0.18, "Up"),
    (0.18, 0.0, 0.06, "Forward low"),
]

for x, y, z, name in positions:
    print(f"Moving to {name}: ({x}, {y}, {z})")
    arm.move_to(x=x, y=y, z=z)
    time.sleep(0.5)

# Go home
print("\nGoing home...")
arm.home()

print("\nDone! Press Enter to exit...")
input()
