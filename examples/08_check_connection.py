#!/usr/bin/env python3
"""
Example 08: Check if xArm is Connected

This script shows how to detect and test xArm connection.
"""
import sys
sys.path.insert(0, '..')

from xarm_controller.hardware import (
    print_ports,
    find_xarm_port,
    test_connection,
    auto_connect
)


def main():
    print("=" * 50)
    print("xArm Connection Checker")
    print("=" * 50)
    
    # Step 1: List all serial ports
    print("\n[1] Available Serial Ports:")
    print("-" * 30)
    print_ports()
    
    # Step 2: Try to auto-detect xArm port
    print("\n[2] Auto-detecting xArm...")
    print("-" * 30)
    port = find_xarm_port()
    
    if port is None:
        print("✗ Could not auto-detect xArm port")
        print("\nPossible reasons:")
        print("  - xArm is not connected")
        print("  - xArm is not powered on")
        print("  - USB cable issue")
        print("  - WSL USB passthrough not configured")
        return
    
    print(f"✓ Likely xArm port: {port}")
    
    # Step 3: Test connection
    print("\n[3] Testing Connection...")
    print("-" * 30)
    
    if test_connection(port):
        print("\n✓ xArm is connected and responding!")
        
        # Step 4: Get more info
        print("\n[4] Getting xArm Info...")
        print("-" * 30)
        
        hw = auto_connect()
        if hw:
            voltage = hw.get_battery_voltage()
            print(f"  Battery voltage: {voltage:.2f}V")
            
            positions = hw.get_joint_positions()
            print(f"  Joint positions (rad): {positions}")
            
            gripper = hw.get_gripper_position()
            print(f"  Gripper position: {gripper:.2f}")
            
            hw.disconnect()
            print("\n✓ Connection test complete!")
    else:
        print("\n✗ xArm not responding on detected port")


if __name__ == "__main__":
    main()
