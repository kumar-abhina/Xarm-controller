#!/usr/bin/env python3
"""
Hiwonder xArm1S Demo
Demonstrates using the real hardware with sim twin visualization
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import time
import numpy as np
from xarm_controller import ArmController
from xarm_controller.hardware.hiwonder import HiwonderXArm


def main():
    # ==================== Configuration ====================
    # Change this to your serial port
    # Linux: '/dev/ttyUSB0' or '/dev/ttyACM0'
    # Windows: 'COM3', 'COM4', etc.
    # USB HID: 'USB'
    PORT = '/dev/ttyUSB0'
    
    # ==================== Initialize ====================
    print("=" * 50)
    print("Hiwonder xArm1S Demo")
    print("=" * 50)
    
    # Create hardware interface
    print(f"\nConnecting to xArm on {PORT}...")
    hardware = HiwonderXArm(port=PORT, debug=False)
    
    # Create controller with sim twin for visualization
    arm = ArmController(
        mode='hardware',
        hardware=hardware,
        sim_twin=True  # Enable visualization
    )
    
    print(f"Visualizer: {arm.viz_url}")
    
    # Check battery
    voltage = hardware.get_battery_voltage()
    print(f"Battery voltage: {voltage:.2f}V")
    
    # ==================== Demo Movements ====================
    
    # Get current position
    print(f"\nCurrent EE position: {arm.get_ee_position()}")
    print(f"Current joints: {np.round(arm.get_joint_positions(), 3)}")
    
    input("\nPress Enter to start demo...")
    
    # Move to home
    print("\n1. Going home...")
    arm.home(speed=0.5)
    time.sleep(1)
    
    # Move to position
    print("\n2. Moving to (0.15, 0, 0.12)...")
    arm.move_to(x=0.15, y=0, z=0.12, speed=0.5)
    time.sleep(0.5)
    
    # Move left
    print("\n3. Moving left...")
    arm.move_to(x=0.12, y=0.05, z=0.10, speed=0.5)
    time.sleep(0.5)
    
    # Move right
    print("\n4. Moving right...")
    arm.move_to(x=0.12, y=-0.05, z=0.10, speed=0.5)
    time.sleep(0.5)
    
    # Gripper demo
    print("\n5. Closing gripper...")
    arm.gripper.close()
    time.sleep(0.5)
    
    print("\n6. Opening gripper...")
    arm.gripper.open()
    time.sleep(0.5)
    
    # Return home
    print("\n7. Returning home...")
    arm.home(speed=0.5)
    
    print("\n✓ Demo complete!")
    
    # ==================== Interactive Mode ====================
    print("\n" + "=" * 50)
    print("Interactive Mode")
    print("=" * 50)
    print("Commands:")
    print("  g x y z  - Go to position")
    print("  j        - Print joint positions")
    print("  h        - Go home")
    print("  o        - Open gripper")
    print("  c        - Close gripper")
    print("  off      - Turn off servos (manual mode)")
    print("  q        - Quit")
    
    while True:
        try:
            cmd = input("\n>> ").strip().lower().split()
            if not cmd:
                continue
            
            if cmd[0] == 'q':
                break
            elif cmd[0] == 'h':
                arm.home()
            elif cmd[0] == 'o':
                arm.gripper.open()
            elif cmd[0] == 'c':
                arm.gripper.close()
            elif cmd[0] == 'off':
                hardware.servo_off()
                print("Servos off - manual mode enabled")
            elif cmd[0] == 'j':
                print(f"Joints: {np.round(arm.get_joint_positions(), 3)}")
                print(f"EE pos: {np.round(arm.get_ee_position(), 4)}")
            elif cmd[0] == 'g' and len(cmd) >= 4:
                x, y, z = float(cmd[1]), float(cmd[2]), float(cmd[3])
                arm.move_to(x=x, y=y, z=z)
            else:
                print("Unknown command")
        
        except ValueError as e:
            print(f"Error: {e}")
        except KeyboardInterrupt:
            break
    
    # Cleanup
    print("\nDisconnecting...")
    arm.disconnect()
    print("Done!")


if __name__ == "__main__":
    main()
