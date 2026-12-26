"""
Gripper Controller - Simple interface for gripper control.
"""
from ..hardware.base import HardwareInterface


class GripperController:
    """
    Controls the robot gripper.
    
    Usage:
        gripper = GripperController(hardware)
        gripper.open()
        gripper.close()
        gripper.set(0.5)  # Half open
    """
    
    def __init__(self, hardware: HardwareInterface):
        self.hardware = hardware
    
    def open(self) -> bool:
        """Open the gripper fully."""
        return self.hardware.open_gripper()
    
    def close(self) -> bool:
        """Close the gripper fully."""
        return self.hardware.close_gripper()
    
    def set(self, position: float) -> bool:
        """
        Set gripper position.
        
        Args:
            position: 0.0 = closed, 1.0 = open
        """
        return self.hardware.set_gripper_position(position)
    
    def get(self) -> float:
        """Get current gripper position (0.0 to 1.0)."""
        return self.hardware.get_gripper_position()
    
    @property
    def is_open(self) -> bool:
        """Check if gripper is fully open."""
        return self.get() > 0.9
    
    @property
    def is_closed(self) -> bool:
        """Check if gripper is fully closed."""
        return self.get() < 0.1
