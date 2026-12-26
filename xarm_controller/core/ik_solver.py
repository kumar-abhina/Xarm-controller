"""
IK Solver - Finds joint angles to reach a target position.

Uses Damped Least Squares method for numerical stability.
"""
import numpy as np
from .robot_model import RobotModel


class IKSolver:
    """
    Inverse Kinematics solver.
    
    Usage:
        solver = IKSolver()
        joints, success, error = solver.solve([0.15, 0, 0.1])
    """
    
    def __init__(self, model=None, max_iterations=100, tolerance=1e-4, damping=1e-6):
        """
        Args:
            model: RobotModel instance (creates one if not provided)
            max_iterations: Maximum solver iterations
            tolerance: Position error threshold in meters
            damping: Damping factor to handle singularities
        """
        self.model = model if model else RobotModel()
        self.max_iterations = max_iterations
        self.tolerance = tolerance
        self.damping = damping
    
    def solve(self, target_position, initial_guess=None):
        """
        Find joint angles to reach target position.
        
        Args:
            target_position: Desired [x, y, z] position
            initial_guess: Starting joint angles (uses home if None)
            
        Returns:
            joint_angles: Solution joint angles
            success: True if converged within tolerance
            error: Final position error in meters
        """
        target = np.asarray(target_position).flatten()
        
        # Start from initial guess or home position
        if initial_guess is None:
            q = self.model.home_configuration()
        else:
            q = np.asarray(initial_guess).flatten().copy()
        
        # Iterative solver
        for _ in range(self.max_iterations):
            # Get current end-effector position
            current_pos, _ = self.model.forward_kinematics(q)
            
            # Calculate position error
            error_vector = target - current_pos
            error = np.linalg.norm(error_vector)
            
            # Check if we're close enough
            if error < self.tolerance:
                return q, True, error
            
            # Get position Jacobian (first 3 rows)
            J = self.model.jacobian(q)[:3, :]
            
            # Damped Least Squares: dq = J^T * (J*J^T + λ²*I)^-1 * error
            # This is more stable than pseudo-inverse near singularities
            JJT = J @ J.T
            damped_matrix = JJT + (self.damping ** 2) * np.eye(3)
            dq = J.T @ np.linalg.solve(damped_matrix, error_vector)
            
            # Update joints with step size of 0.5 for stability
            q = q + 0.5 * dq
            q = self.model.clamp_joints(q)
        
        # Return best solution found (even if not converged)
        current_pos, _ = self.model.forward_kinematics(q)
        final_error = np.linalg.norm(target - current_pos)
        return q, False, final_error
