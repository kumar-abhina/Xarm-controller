#!/usr/bin/env python3
"""
Example 06: Hardware Pick and Place
Pick and place demo with real Hiwonder xArm1S
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
import numpy as np
from xarm_control import ArmController
from xarm_control.hardware.hiwonder import HiwonderXArm

# ==================== Configuration ====================
PORT = '/dev/ttyUSB0'

# Pick and place locations (adjust for your setup)
PICK_POS = [0.15, 0.05, 0.04]   # Where to pick
PLACE_POS = [0.15, -0.05, 0.04]  # Where to place
SAFE_HEIGHT = 0.12  # Safe height for moving

# ==================== Connect ====================
print("=" * 50)
print("Hardware Pick and Place Demo")
print("=" * 50)

print(f"\nConnecting to xArm on {PORT}...")
hardware = HiwonderXArm(port=PORT)

arm = ArmController(
    mode='hardware',
    hardware=hardware,
    sim_twin=True
)

print(f"Visualizer: {arm.viz_url}")
print(f"Battery: {hardware.get_battery_voltage():.2f}V")

# Add markers for pick/place locations
arm.add_marker("pick", PICK_POS, color=[0, 1, 0])
arm.add_marker("place", PLACE_POS, color=[1, 0, 0])

input("\nPress Enter to start pick and place (robot will move!)...")

def pick_and_place(pick_pos, place_pos, safe_z=SAFE_HEIGHT):
    """Execute one pick and place cycle"""
    
    # 1. Move above pick position
    print("  Moving above pick...")
    arm.move_to(x=pick_pos[0], y=pick_pos[1], z=safe_z, speed=0.4)
    time.sleep(0.3)
    
    # 2. Open gripper
    print("  Opening gripper...")
    arm.gripper.open()
    time.sleep(0.3)
    
    # 3. Move down to pick
    print("  Moving down...")
    arm.move_to(x=pick_pos[0], y=pick_pos[1], z=pick_pos[2], speed=0.3)
    time.sleep(0.3)
    
    # 4. Close gripper
    print("  Closing gripper (grabbing)...")
    arm.gripper.close()
    time.sleep(0.5)
    
    # 5. Lift up
    print("  Lifting...")
    arm.move_to(x=pick_pos[0], y=pick_pos[1], z=safe_z, speed=0.3)
    time.sleep(0.3)
    
    # 6. Move to place position
    print("  Moving to place location...")
    arm.move_to(x=place_pos[0], y=place_pos[1], z=safe_z, speed=0.4)
    time.sleep(0.3)
    
    # 7. Move down to place
    print("  Lowering...")
    arm.move_to(x=place_pos[0], y=place_pos[1], z=place_pos[2], speed=0.3)
    time.sleep(0.3)
    
    # 8. Open gripper
    print("  Opening gripper (releasing)...")
    arm.gripper.open()
    time.sleep(0.3)
    
    # 9. Move up
    print("  Moving up...")
    arm.move_to(x=place_pos[0], y=place_pos[1], z=safe_z, speed=0.3)
    time.sleep(0.3)

# ==================== Execute ====================
print("\n--- Pick and Place Cycle 1 ---")
pick_and_place(PICK_POS, PLACE_POS)

print("\n--- Pick and Place Cycle 2 (reverse) ---")
pick_and_place(PLACE_POS, PICK_POS)

# Home
print("\nGoing home...")
arm.home(speed=0.3)

print("\n✓ Pick and place demo complete!")
input("Press Enter to exit...")
arm.disconnect()
