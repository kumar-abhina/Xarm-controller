#!/usr/bin/env python3
"""
Example 04: Basic Hardware Control
Simple movements with real Hiwonder xArm1S
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
import numpy as np
from xarm_control import ArmController
from xarm_control.hardware.hiwonder import HiwonderXArm

# ==================== Configuration ====================
PORT = '/dev/ttyUSB0'  # Change to your port (COM3 on Windows)

# ==================== Connect ====================
print("=" * 50)
print("Hardware Basic Demo")
print("=" * 50)

print(f"\nConnecting to xArm on {PORT}...")
hardware = HiwonderXArm(port=PORT, debug=False)

arm = ArmController(
    mode='hardware',
    hardware=hardware,
    sim_twin=True  # Visualization
)

print(f"Visualizer: {arm.viz_url}")

# Battery check
voltage = hardware.get_battery_voltage()
print(f"Battery: {voltage:.2f}V")

if voltage < 6.0:
    print("WARNING: Low battery!")

# Current state
print(f"\nCurrent EE position: {np.round(arm.get_ee_position(), 4)}")
print(f"Current joints: {np.round(np.degrees(arm.get_joint_positions()), 1)}°")

input("\nPress Enter to start (robot will move!)...")

# ==================== Movements ====================
print("\n--- Basic Movements ---")

# Home first
print("1. Going home...")
arm.home(speed=0.3)
time.sleep(1)

# Move to positions
positions = [
    (0.14, 0.0, 0.12, "Center"),
    (0.12, 0.04, 0.10, "Left"),
    (0.12, -0.04, 0.10, "Right"),
    (0.16, 0.0, 0.08, "Forward"),
]

for x, y, z, name in positions:
    print(f"2. Moving to {name}: ({x}, {y}, {z})")
    arm.move_to(x=x, y=y, z=z, speed=0.4)
    time.sleep(0.5)

# Home
print("3. Going home...")
arm.home(speed=0.3)

print("\n✓ Demo complete!")
input("Press Enter to exit...")
arm.disconnect()
