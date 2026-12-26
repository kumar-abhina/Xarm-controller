"""
Hardware Interface - Abstract base class for robot hardware.

Implement this class to add support for your robot hardware.
"""
from abc import ABC, abstractmethod
import numpy as np


class HardwareInterface(ABC):
    """
    Abstract interface for robot hardware.
    
    To support a new robot, create a class that inherits from this
    and implements all the abstract methods.
    
    Example:
        class MyRobot(HardwareInterface):
            def connect(self):
                # Connect to your robot
                return True
            
            def get_joint_positions(self):
                # Read joint angles from hardware
                return np.zeros(5)
            
            # ... implement other methods
    """
    
    @abstractmethod
    def connect(self) -> bool:
        """Connect to the robot. Returns True if successful."""
        pass
    
    @abstractmethod
    def disconnect(self):
        """Disconnect from the robot."""
        pass
    
    @abstractmethod
    def is_connected(self) -> bool:
        """Check if connected to the robot."""
        pass
    
    @abstractmethod
    def get_joint_positions(self) -> np.ndarray:
        """Read current joint positions in radians."""
        pass
    
    @abstractmethod
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        """
        Command robot to move to joint positions.
        
        Args:
            positions: Target joint angles in radians
            speed: Movement speed (0.0 to 1.0)
            
        Returns:
            True if command was accepted
        """
        pass
    
    @abstractmethod
    def get_gripper_position(self) -> float:
        """Get gripper position: 0.0 = closed, 1.0 = open."""
        pass
    
    @abstractmethod
    def set_gripper_position(self, position: float) -> bool:
        """Set gripper position: 0.0 = closed, 1.0 = open."""
        pass
    
    @property
    @abstractmethod
    def n_joints(self) -> int:
        """Number of arm joints (not including gripper)."""
        pass
    
    # Convenience methods (can be overridden)
    
    def open_gripper(self) -> bool:
        """Open the gripper fully."""
        return self.set_gripper_position(1.0)
    
    def close_gripper(self) -> bool:
        """Close the gripper fully."""
        return self.set_gripper_position(0.0)
    
    def home(self) -> bool:
        """Move all joints to zero position."""
        return self.set_joint_positions(np.zeros(self.n_joints))
