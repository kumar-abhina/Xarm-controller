"""
xArm Controller Package
=======================

Easy-to-use control for xArm robots with IK, trajectories, and hardware support.

Quick Start:
    from xarm_controller import ArmController
    
    # Simulation mode
    arm = ArmController(mode='sim')
    arm.move_to(0.15, 0, 0.1)
    arm.gripper.close()
    
    # Hardware mode
    from xarm_controller import HiwonderXArm
    arm = ArmController(mode='hardware', hardware=HiwonderXArm(port='COM3'))
"""

from .control.arm_controller import ArmController
from .control.gripper import GripperController
from .core.robot_model import RobotModel
from .core.ik_solver import IKSolver
from .core.trajectory import TrajectoryGenerator
from .hardware.hiwonder import HiwonderXArm
from .hardware.utils import (
    auto_connect,
    find_xarm_port,
    print_ports,
    test_connection,
    list_serial_ports
)

__version__ = '0.1.0'

__all__ = [
    'ArmController',
    'GripperController',
    'RobotModel',
    'IKSolver',
    'TrajectoryGenerator',
    'HiwonderXArm',
    'auto_connect',
    'find_xarm_port',
    'print_ports',
    'test_connection',
    'list_serial_ports',
]
