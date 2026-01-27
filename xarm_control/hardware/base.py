"""
Hardware Interface - Abstract base class for robot hardware

Implement this interface with your own hardware driver.
"""
from abc import ABC, abstractmethod
import numpy as np
from typing import Optional


class HardwareInterface(ABC):
    """
    Abstract hardware interface for xArm
    
    Implement this class with your own hardware driver:
    
    Example:
        class MyHardware(HardwareInterface):
            def __init__(self):
                self.robot = MyRobotDriver()
            
            def get_joint_positions(self):
                return self.robot.read_joints()
            
            def set_joint_positions(self, positions, speed=1.0):
                self.robot.move_joints(positions, speed)
            
            # ... implement other methods
    """
    
    @abstractmethod
    def connect(self) -> bool:
        """
        Connect to hardware
        
        Returns:
            success: True if connected
        """
        pass
    
    @abstractmethod
    def disconnect(self) -> None:
        """Disconnect from hardware"""
        pass
    
    @abstractmethod
    def is_connected(self) -> bool:
        """Check if connected to hardware"""
        pass
    
    @abstractmethod
    def get_joint_positions(self) -> np.ndarray:
        """
        Get current joint positions
        
        Returns:
            positions: Joint positions in radians (n_joints,)
        """
        pass
    
    @abstractmethod
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        """
        Command joint positions
        
        Args:
            positions: Target joint positions in radians
            speed: Movement speed (0.0 to 1.0)
            
        Returns:
            success: True if command accepted
        """
        pass
    
    @abstractmethod
    def get_gripper_position(self) -> float:
        """
        Get gripper position
        
        Returns:
            position: 0.0 (closed) to 1.0 (open)
        """
        pass
    
    @abstractmethod
    def set_gripper_position(self, position: float) -> bool:
        """
        Set gripper position
        
        Args:
            position: 0.0 (closed) to 1.0 (open)
            
        Returns:
            success: True if command accepted
        """
        pass
    
    def open_gripper(self) -> bool:
        """Open gripper fully"""
        return self.set_gripper_position(1.0)
    
    def close_gripper(self) -> bool:
        """Close gripper fully"""
        return self.set_gripper_position(0.0)
    
    @property
    @abstractmethod
    def n_joints(self) -> int:
        """Number of arm joints"""
        pass
    
    def home(self) -> bool:
        """Move to home position"""
        return self.set_joint_positions(np.zeros(self.n_joints))
    
    def emergency_stop(self) -> None:
        """Emergency stop - override if hardware supports it"""
        pass
