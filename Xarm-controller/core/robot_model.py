"""
Robot Model - Loads URDF and computes kinematics using Pinocchio.
"""
import numpy as np
import os
import pinocchio as pin


class RobotModel:
    """
    Wrapper around Pinocchio for robot kinematics.
    
    Usage:
        model = RobotModel()
        position, rotation = model.forward_kinematics([0, 0, 0, 0, 0])
    """
    
    def __init__(self, urdf_path=None):
        # Find URDF file
        if urdf_path is None:
            urdf_path = os.path.join(os.path.dirname(__file__), '..', '..', 'urdf', 'xarm.urdf')
        
        if not os.path.exists(urdf_path):
            raise FileNotFoundError(f"URDF not found: {urdf_path}")
        
        # Load robot model
        self.urdf_path = urdf_path
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        
        # Get end-effector frame ID
        self.ee_frame_id = self.model.getFrameId("ee_link")
        
        # Store joint info
        self.n_joints = self.model.nq
        self.q_min = self.model.lowerPositionLimit.copy()
        self.q_max = self.model.upperPositionLimit.copy()
    
    def forward_kinematics(self, joint_angles):
        """
        Compute end-effector position and rotation from joint angles.
        
        Args:
            joint_angles: Array of joint positions in radians
            
        Returns:
            position: [x, y, z] in meters
            rotation: 3x3 rotation matrix
        """
        q = np.asarray(joint_angles).flatten()
        
        # Run forward kinematics
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        
        # Get end-effector pose
        pose = self.data.oMf[self.ee_frame_id]
        return pose.translation.copy(), pose.rotation.copy()
    
    def jacobian(self, joint_angles):
        """
        Compute the Jacobian matrix at given joint configuration.
        
        The Jacobian relates joint velocities to end-effector velocities.
        
        Returns:
            6 x n_joints matrix (first 3 rows = linear, last 3 = angular)
        """
        q = np.asarray(joint_angles).flatten()
        
        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        
        return pin.getFrameJacobian(
            self.model, self.data, self.ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
    
    def clamp_joints(self, joint_angles):
        """Clamp joint angles to their limits."""
        return np.clip(joint_angles, self.q_min, self.q_max)
    
    def home_configuration(self):
        """Return the home position (all zeros)."""
        return np.zeros(self.n_joints)
