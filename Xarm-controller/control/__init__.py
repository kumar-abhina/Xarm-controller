"""
Control module - High-level robot control.
"""
from .arm_controller import ArmController
from .gripper import GripperController

__all__ = [
    'ArmController',
    'GripperController',
]
