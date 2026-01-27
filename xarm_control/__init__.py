"""
xArm Control Package
====================

Easy-to-use IK control for xArm with simulation and hardware support.

Usage:
    from xarm_control import ArmController
    
    # Simulation mode
    arm = ArmController(mode='sim')
    
    # Hardware mode with sim twin
    arm = ArmController(mode='hardware', sim_twin=True)
    
    # Move to position
    arm.move_to(x=0.15, y=0, z=0.1)
    
    # Gripper
    arm.gripper.close()
    
    # Check connection
    from xarm_control import auto_connect, print_ports
    print_ports()
    hw = auto_connect()
"""

from .control.arm_controller import ArmController
from .core.robot_model import RobotModel
from .core.ik_solver import IKSolver
from .core.trajectory import TrajectoryGenerator
from .hardware import (
    auto_connect,
    find_xarm_port,
    print_ports,
    test_connection,
    list_serial_ports
)

__version__ = '0.1.0'
__all__ = [
    'ArmController', 
    'RobotModel', 
    'IKSolver', 
    'TrajectoryGenerator',
    'auto_connect',
    'find_xarm_port',
    'print_ports',
    'test_connection',
    'list_serial_ports'
]
