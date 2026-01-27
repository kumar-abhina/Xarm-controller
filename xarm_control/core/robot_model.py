"""
Robot Model - Pinocchio wrapper for xArm kinematics
"""
import numpy as np
import os
from typing import Tuple, Optional

try:
    import pinocchio as pin
except ImportError:
    raise ImportError("Pinocchio required. Install: pip install pin")


class RobotModel:
    """
    Pinocchio-based robot model for forward/inverse kinematics
    
    Example:
        model = RobotModel()
        pos, rot = model.forward_kinematics([0, 0, 0, 0, 0])
        jacobian = model.jacobian([0, 0, 0, 0, 0])
    """
    
    def __init__(self, urdf_path: str = None):
        """
        Initialize robot model from URDF
        
        Args:
            urdf_path: Path to URDF file. Uses default if None.
        """
        if urdf_path is None:
            urdf_path = os.path.join(
                os.path.dirname(__file__), '..', '..', 'urdf', 'xarm.urdf'
            )
        
        if not os.path.exists(urdf_path):
            raise FileNotFoundError(f"URDF not found: {urdf_path}")
        
        self.urdf_path = urdf_path
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        
        # End effector frame
        self.ee_frame_name = "ee_link"
        self.ee_frame_id = self.model.getFrameId(self.ee_frame_name)
        
        # Joint info
        self.n_joints = self.model.nq
        self.joint_names = [self.model.names[i] for i in range(1, self.model.njoints)]
        
        # Limits
        self.q_min = self.model.lowerPositionLimit.copy()
        self.q_max = self.model.upperPositionLimit.copy()
    
    def forward_kinematics(self, q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Compute forward kinematics
        
        Args:
            q: Joint positions (n_joints,)
            
        Returns:
            position: EE position (3,)
            rotation: EE rotation matrix (3, 3)
        """
        q = np.asarray(q).flatten()
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        
        pose = self.data.oMf[self.ee_frame_id]
        return pose.translation.copy(), pose.rotation.copy()
    
    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """
        Compute geometric Jacobian at configuration q
        
        Args:
            q: Joint positions
            
        Returns:
            J: Jacobian matrix (6, n_joints)
        """
        q = np.asarray(q).flatten()
        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        
        return pin.getFrameJacobian(
            self.model, self.data,
            self.ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
    
    def clamp_joints(self, q: np.ndarray) -> np.ndarray:
        """Clamp joint values to limits"""
        return np.clip(q, self.q_min, self.q_max)
    
    def random_configuration(self) -> np.ndarray:
        """Get random valid joint configuration"""
        return np.random.uniform(self.q_min, self.q_max)
    
    def home_configuration(self) -> np.ndarray:
        """Get home (zero) configuration"""
        return np.zeros(self.n_joints)
