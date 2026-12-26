"""
Core module - Kinematics and trajectory generation.
"""
from .robot_model import RobotModel
from .ik_solver import IKSolver
from .trajectory import TrajectoryGenerator, TrajectoryPoint

__all__ = [
    'RobotModel',
    'IKSolver',
    'TrajectoryGenerator',
    'TrajectoryPoint',
]
