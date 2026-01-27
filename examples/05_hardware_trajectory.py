#!/usr/bin/env python3
"""
Example 05: Hardware Trajectory Demo
Trajectory following with real Hiwonder xArm1S
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
import numpy as np
from xarm_control import ArmController
from xarm_control.hardware.hiwonder import HiwonderXArm

# ==================== Configuration ====================
PORT = '/dev/ttyUSB0'  # Change to your port

# ==================== Connect ====================
print("=" * 50)
print("Hardware Trajectory Demo")
print("=" * 50)

print(f"\nConnecting to xArm on {PORT}...")
hardware = HiwonderXArm(port=PORT)
hardware.set_move_duration(400)  # Faster moves

arm = ArmController(
    mode='hardware',
    hardware=hardware,
    sim_twin=True
)

print(f"Visualizer: {arm.viz_url}")
print(f"Battery: {hardware.get_battery_voltage():.2f}V")

input("\nPress Enter to start trajectory demo (robot will move!)...")

# ==================== Waypoint Trajectory ====================
print("\n--- Waypoint Trajectory ---")

# Safe waypoints within workspace
waypoints = [
    [0.12, 0.0, 0.14],
    [0.14, 0.03, 0.10],
    [0.14, -0.03, 0.10],
    [0.12, 0.0, 0.14],
]

# Add markers
for i, wp in enumerate(waypoints):
    arm.add_marker(f"wp_{i}", wp, color=[0, 1, 0])

print("Following waypoints...")
arm.follow_trajectory(waypoints)
time.sleep(1)

# ==================== Linear Trajectory ====================
print("\n--- Linear Trajectory ---")

target = [0.16, 0.0, 0.08]
arm.add_marker("linear_target", target, color=[1, 0, 0])

print(f"Moving in straight line to {target}...")
arm.follow_linear(target, duration=2.0)
time.sleep(1)

# ==================== Circular Trajectory ====================
print("\n--- Circular Trajectory ---")

center = [0.13, 0.0, 0.11]
radius = 0.025  # Small circle for safety
arm.add_marker("circle_center", center, color=[0, 0, 1])

print(f"Drawing circle (radius={radius}m)...")
arm.follow_circular(center, radius=radius, plane='xy', duration=4.0)
time.sleep(1)

# ==================== Square Pattern ====================
print("\n--- Square Pattern ---")

size = 0.03
cx, cy, cz = 0.14, 0.0, 0.10

square = [
    [cx - size, cy - size, cz],
    [cx + size, cy - size, cz],
    [cx + size, cy + size, cz],
    [cx - size, cy + size, cz],
    [cx - size, cy - size, cz],
]

print("Drawing square...")
arm.follow_trajectory(square)
time.sleep(1)

# ==================== Home ====================
print("\nGoing home...")
arm.home(speed=0.3)

print("\n✓ Trajectory demo complete!")
input("Press Enter to exit...")
arm.disconnect()
