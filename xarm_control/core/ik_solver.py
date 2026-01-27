"""
IK Solver - Inverse Kinematics using Damped Least Squares
"""
import numpy as np
from typing import Tuple, Optional
import pinocchio as pin

from .robot_model import RobotModel


class IKSolver:
    """
    Inverse Kinematics solver using Damped Least Squares
    
    Example:
        solver = IKSolver()
        q, success, error = solver.solve([0.15, 0, 0.1])
    """
    
    def __init__(self, model: RobotModel = None,
                 max_iterations: int = 100,
                 tolerance: float = 1e-4,
                 damping: float = 1e-6):
        """
        Initialize IK solver
        
        Args:
            model: RobotModel instance (creates default if None)
            max_iterations: Max iterations for convergence
            tolerance: Position error tolerance (meters)
            damping: Damping factor for singularity robustness
        """
        self.model = model or RobotModel()
        self.max_iterations = max_iterations
        self.tolerance = tolerance
        self.damping = damping
    
    def solve(self, target_position: np.ndarray,
              q_init: np.ndarray = None) -> Tuple[np.ndarray, bool, float]:
        """
        Solve IK for target position
        
        Args:
            target_position: Desired EE position [x, y, z]
            q_init: Initial joint guess (uses current or home if None)
            
        Returns:
            q_solution: Joint angles
            success: Whether converged
            error: Final position error (meters)
        """
        target = np.asarray(target_position).flatten()
        
        if q_init is None:
            q = self.model.home_configuration()
        else:
            q = np.asarray(q_init).flatten().copy()
        
        for _ in range(self.max_iterations):
            # Current position
            current_pos, _ = self.model.forward_kinematics(q)
            
            # Error
            error = target - current_pos
            error_norm = np.linalg.norm(error)
            
            if error_norm < self.tolerance:
                return q, True, error_norm
            
            # Jacobian (position only)
            J = self.model.jacobian(q)[:3, :]
            
            # Damped Least Squares
            JJT = J @ J.T
            damped = JJT + self.damping**2 * np.eye(3)
            dq = J.T @ np.linalg.solve(damped, error)
            
            # Update
            q = q + 0.5 * dq
            q = self.model.clamp_joints(q)
        
        # Return best solution
        current_pos, _ = self.model.forward_kinematics(q)
        final_error = np.linalg.norm(target - current_pos)
        return q, False, final_error
    
    def solve_pose(self, target_position: np.ndarray,
                   target_rotation: np.ndarray,
                   q_init: np.ndarray = None,
                   orientation_weight: float = 0.5) -> Tuple[np.ndarray, bool, Tuple[float, float]]:
        """
        Solve IK for full pose (position + orientation)
        
        Args:
            target_position: Desired position [x, y, z]
            target_rotation: Desired rotation matrix (3x3)
            q_init: Initial joint guess
            orientation_weight: Weight for orientation vs position
            
        Returns:
            q_solution: Joint angles
            success: Whether converged
            errors: (position_error, orientation_error)
        """
        target_pos = np.asarray(target_position).flatten()
        target_rot = np.asarray(target_rotation)
        target_pose = pin.SE3(target_rot, target_pos)
        
        if q_init is None:
            q = self.model.home_configuration()
        else:
            q = np.asarray(q_init).flatten().copy()
        
        for _ in range(self.max_iterations):
            # Current pose
            current_pos, current_rot = self.model.forward_kinematics(q)
            current_pose = pin.SE3(current_rot, current_pos)
            
            # SE3 error
            error_se3 = pin.log6(current_pose.inverse() * target_pose)
            error = error_se3.vector
            error[3:] *= orientation_weight
            
            pos_error = np.linalg.norm(error[:3])
            
            if pos_error < self.tolerance:
                rot_error = np.linalg.norm(error[3:])
                return q, True, (pos_error, rot_error)
            
            # Full Jacobian
            J = self.model.jacobian(q)
            
            # Damped Least Squares
            JJT = J @ J.T
            damped = JJT + self.damping**2 * np.eye(6)
            dq = J.T @ np.linalg.solve(damped, error)
            
            q = q + 0.5 * dq
            q = self.model.clamp_joints(q)
        
        # Final errors
        current_pos, current_rot = self.model.forward_kinematics(q)
        pos_error = np.linalg.norm(target_pos - current_pos)
        rot_error = np.linalg.norm(pin.log3(current_rot.T @ target_rot))
        
        return q, False, (pos_error, rot_error)
