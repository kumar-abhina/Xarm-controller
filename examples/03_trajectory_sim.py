#!/usr/bin/env python3
"""
Example 03: Trajectory Following (Simulation)
Demonstrates waypoint, linear, and circular trajectories
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
from xarm_controller import ArmController

arm = ArmController(mode='sim')
print(f"Visualizer: {arm.viz_url}\n")

input("Press Enter to start trajectory demo...")

# ==================== Waypoint Trajectory ====================
print("\n--- Waypoint Trajectory ---")
print("Following a series of waypoints...")

waypoints = [
    [0.12, 0.0, 0.15],
    [0.15, 0.05, 0.10],
    [0.18, 0.0, 0.08],
    [0.15, -0.05, 0.10],
    [0.12, 0.0, 0.15],
]

# Add markers for visualization
for i, wp in enumerate(waypoints):
    arm.add_marker(f"wp_{i}", wp, color=[0, 1, 0])

arm.follow_trajectory(waypoints)
time.sleep(1)

# ==================== Linear Trajectory ====================
print("\n--- Linear Trajectory ---")
print("Moving in a straight line...")

start = arm.get_ee_position()
end = [0.18, 0.0, 0.08]

arm.add_marker("linear_target", end, color=[1, 0, 0])
arm.follow_linear(end, duration=2.0)
time.sleep(1)

# ==================== Circular Trajectory ====================
print("\n--- Circular Trajectory (XY plane) ---")
center = [0.14, 0.0, 0.10]
arm.add_marker("circle_center", center, color=[0, 0, 1])

print(f"Drawing circle around {center}...")
arm.follow_circular(center, radius=0.04, plane='xy', duration=3.0)
time.sleep(1)

# ==================== Circular in XZ plane ====================
print("\n--- Circular Trajectory (XZ plane) ---")
center2 = [0.15, 0.0, 0.12]
arm.add_marker("circle_center2", center2, color=[1, 1, 0])

print(f"Drawing circle in XZ plane...")
arm.follow_circular(center2, radius=0.03, plane='xz', duration=3.0)
time.sleep(1)

# Home
print("\nGoing home...")
arm.home()

print("\n✓ Trajectory demo complete!")
input("Press Enter to exit...")
