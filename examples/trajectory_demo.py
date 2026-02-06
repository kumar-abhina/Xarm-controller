#!/usr/bin/env python3
"""
Trajectory Demo
Shows trajectory generation and execution
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
from xarm_controller import ArmController

arm = ArmController(mode='sim')
print(f"Visualizer: {arm.viz_url}")

# Waypoint trajectory
print("\n=== Waypoint Trajectory ===")
waypoints = [
    [0.12, 0, 0.15],
    [0.15, 0.05, 0.10],
    [0.15, -0.05, 0.10],
    [0.12, 0, 0.15],
]

# Add markers for waypoints
for i, wp in enumerate(waypoints):
    arm.add_marker(f"wp_{i}", wp, color=[0, 1, 0])

print("Following waypoints...")
arm.follow_trajectory(waypoints)

time.sleep(1)

# Linear trajectory
print("\n=== Linear Trajectory ===")
arm.add_marker("target", [0.18, 0, 0.08], color=[1, 0, 0])
print("Moving in straight line...")
arm.follow_linear([0.18, 0, 0.08], duration=2.0)

time.sleep(1)

# Circular trajectory
print("\n=== Circular Trajectory ===")
center = [0.14, 0, 0.12]
arm.add_marker("center", center, color=[0, 0, 1])
print("Executing circular motion...")
arm.follow_circular(center, radius=0.04, plane='xy', duration=3.0)

# Home
print("\nGoing home...")
arm.home()

print("\nDone! Press Enter to exit...")
input()
