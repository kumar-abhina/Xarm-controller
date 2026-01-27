#!/usr/bin/env python3
"""
Example 07: Interactive Control
Interactive control for both simulation and hardware
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import argparse
import time
import numpy as np
from xarm_control import ArmController
from xarm_control.hardware.hiwonder import HiwonderXArm


def main():
    parser = argparse.ArgumentParser(description='Interactive xArm Control')
    parser.add_argument('--port', type=str, default=None,
                        help='Serial port for hardware (e.g., /dev/ttyUSB0, COM3)')
    parser.add_argument('--sim', action='store_true',
                        help='Use simulation mode')
    args = parser.parse_args()
    
    # ==================== Setup ====================
    print("=" * 50)
    print("Interactive xArm Control")
    print("=" * 50)
    
    if args.sim or args.port is None:
        print("\nMode: SIMULATION")
        arm = ArmController(mode='sim')
    else:
        print(f"\nMode: HARDWARE ({args.port})")
        hardware = HiwonderXArm(port=args.port)
        arm = ArmController(mode='hardware', hardware=hardware, sim_twin=True)
        print(f"Battery: {hardware.get_battery_voltage():.2f}V")
    
    print(f"Visualizer: {arm.viz_url}")
    
    # ==================== Help ====================
    print("\n" + "-" * 50)
    print("Commands:")
    print("-" * 50)
    print("  g X Y Z      - Go to position (meters)")
    print("  r DX DY DZ   - Move relative")
    print("  j J0 J1 J2 J3 J4 - Set joints (degrees)")
    print("  h            - Go home")
    print("  p            - Print current state")
    print("  o            - Open gripper")
    print("  c            - Close gripper")
    print("  circle       - Draw circle")
    print("  square       - Draw square")
    print("  off          - Turn off servos (hardware only)")
    print("  q            - Quit")
    print("-" * 50)
    
    # ==================== Main Loop ====================
    while True:
        try:
            cmd = input("\n>> ").strip().split()
            if not cmd:
                continue
            
            action = cmd[0].lower()
            
            if action == 'q':
                break
            
            elif action == 'h':
                print("Going home...")
                arm.home()
            
            elif action == 'p':
                pos = arm.get_ee_position()
                joints = arm.get_joint_positions()
                print(f"EE Position: [{pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f}]")
                print(f"Joints (deg): {np.round(np.degrees(joints), 1)}")
            
            elif action == 'o':
                print("Opening gripper...")
                arm.gripper.open()
            
            elif action == 'c':
                print("Closing gripper...")
                arm.gripper.close()
            
            elif action == 'g' and len(cmd) >= 4:
                x, y, z = float(cmd[1]), float(cmd[2]), float(cmd[3])
                print(f"Moving to ({x}, {y}, {z})...")
                success = arm.move_to(x=x, y=y, z=z)
                if success:
                    print(f"Done. New position: {np.round(arm.get_ee_position(), 4)}")
            
            elif action == 'r' and len(cmd) >= 4:
                dx, dy, dz = float(cmd[1]), float(cmd[2]), float(cmd[3])
                print(f"Moving relative ({dx}, {dy}, {dz})...")
                arm.move_relative(dx=dx, dy=dy, dz=dz)
            
            elif action == 'j' and len(cmd) >= 6:
                joints_deg = [float(cmd[i]) for i in range(1, 6)]
                joints_rad = np.radians(joints_deg)
                print(f"Setting joints to {joints_deg}°...")
                arm.move_joints(joints_rad)
            
            elif action == 'circle':
                center = arm.get_ee_position()
                center[2] = 0.10
                print(f"Drawing circle at {np.round(center, 3)}...")
                arm.follow_circular(center, radius=0.03, plane='xy', duration=3.0)
            
            elif action == 'square':
                pos = arm.get_ee_position()
                size = 0.025
                square = [
                    [pos[0] - size, pos[1] - size, pos[2]],
                    [pos[0] + size, pos[1] - size, pos[2]],
                    [pos[0] + size, pos[1] + size, pos[2]],
                    [pos[0] - size, pos[1] + size, pos[2]],
                    [pos[0] - size, pos[1] - size, pos[2]],
                ]
                print("Drawing square...")
                arm.follow_trajectory(square)
            
            elif action == 'off':
                if hasattr(arm, 'hardware') and hasattr(arm.hardware, 'servo_off'):
                    arm.hardware.servo_off()
                    print("Servos off - manual mode")
                else:
                    print("Only available in hardware mode")
            
            else:
                print("Unknown command. Type 'q' to quit.")
        
        except ValueError as e:
            print(f"Error: {e}")
        except KeyboardInterrupt:
            break
    
    print("\nDisconnecting...")
    arm.disconnect()
    print("Bye!")


if __name__ == "__main__":
    main()
