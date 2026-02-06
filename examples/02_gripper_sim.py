#!/usr/bin/env python3
"""
Example 02: Gripper Control (Simulation)
Demonstrates gripper open/close and pick-place motion
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
from xarm_controller import ArmController

arm = ArmController(mode='sim')
print(f"Visualizer: {arm.viz_url}\n")

input("Press Enter to start pick and place demo...")

# Simulated pick and place
print("\n--- Pick and Place Demo ---")

# Move above object
print("1. Moving above object...")
arm.move_to(x=0.15, y=0.05, z=0.12)
time.sleep(0.3)

# Open gripper
print("2. Opening gripper...")
arm.gripper.open()
time.sleep(0.3)

# Move down to object
print("3. Moving down to object...")
arm.move_to(x=0.15, y=0.05, z=0.06)
time.sleep(0.3)

# Close gripper (grab object)
print("4. Closing gripper (grabbing)...")
arm.gripper.close()
time.sleep(0.3)

# Lift object
print("5. Lifting object...")
arm.move_to(x=0.15, y=0.05, z=0.15)
time.sleep(0.3)

# Move to place location
print("6. Moving to place location...")
arm.move_to(x=0.15, y=-0.05, z=0.15)
time.sleep(0.3)

# Lower object
print("7. Lowering object...")
arm.move_to(x=0.15, y=-0.05, z=0.06)
time.sleep(0.3)

# Release object
print("8. Opening gripper (releasing)...")
arm.gripper.open()
time.sleep(0.3)

# Move up and away
print("9. Moving away...")
arm.move_to(x=0.15, y=-0.05, z=0.12)
time.sleep(0.3)

# Home
print("10. Going home...")
arm.home()

print("\n✓ Pick and place complete!")
input("Press Enter to exit...")
