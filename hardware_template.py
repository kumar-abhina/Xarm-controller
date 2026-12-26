#!/usr/bin/env python3
"""
Hardware Template
Template for implementing your own hardware driver
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
from xarm_controller.hardware.base import HardwareInterface
from xarm_controller import ArmController


class MyHardware(HardwareInterface):
    """
    Template hardware interface - implement with your driver
    
    Replace the placeholder code with your actual hardware communication
    """
    
    def __init__(self):
        self._connected = False
        self._n_joints = 5
        # Initialize your hardware driver here
        # self.driver = YourDriver()
    
    def connect(self) -> bool:
        # Connect to your hardware
        # self.driver.connect()
        self._connected = True
        print("[MyHardware] Connected")
        return True
    
    def disconnect(self) -> None:
        # Disconnect from hardware
        # self.driver.disconnect()
        self._connected = False
        print("[MyHardware] Disconnected")
    
    def is_connected(self) -> bool:
        return self._connected
    
    def get_joint_positions(self) -> np.ndarray:
        if not self._connected:
            raise RuntimeError("Not connected")
        
        # Read joint positions from hardware
        # return self.driver.read_joints()
        
        # Placeholder - replace with actual reading
        return np.zeros(self._n_joints)
    
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        if not self._connected:
            raise RuntimeError("Not connected")
        
        positions = np.asarray(positions).flatten()
        
        # Send joint positions to hardware
        # self.driver.move_joints(positions, speed)
        
        print(f"[MyHardware] Moving to: {np.round(positions, 3)}")
        return True
    
    def get_gripper_position(self) -> float:
        if not self._connected:
            raise RuntimeError("Not connected")
        
        # Read gripper position
        # return self.driver.read_gripper()
        
        return 1.0  # Placeholder
    
    def set_gripper_position(self, position: float) -> bool:
        if not self._connected:
            raise RuntimeError("Not connected")
        
        # Set gripper position
        # self.driver.move_gripper(position)
        
        print(f"[MyHardware] Gripper: {position}")
        return True
    
    @property
    def n_joints(self) -> int:
        return self._n_joints


# Example usage
if __name__ == "__main__":
    # Create your hardware instance
    hardware = MyHardware()
    
    # Create controller with hardware and sim twin for visualization
    arm = ArmController(
        mode='hardware',
        hardware=hardware,
        sim_twin=True  # Enable visualization
    )
    
    print(f"Visualizer: {arm.viz_url}")
    
    # Now use the arm
    arm.move_to(x=0.15, y=0, z=0.1)
    arm.gripper.close()
    arm.home()
    
    print("\nDone!")
