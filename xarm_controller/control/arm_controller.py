"""
Arm Controller - Main interface for controlling the xArm.

Combines IK solving, trajectory generation, and hardware control.
"""
import numpy as np
import time
from typing import List, Optional, Tuple

from ..core.robot_model import RobotModel
from ..core.ik_solver import IKSolver
from ..core.trajectory import TrajectoryGenerator
from ..hardware.base import HardwareInterface
from ..hardware.sim import SimulatedHardware
from .gripper import GripperController


class ArmController:
    """
    High-level arm controller.
    
    Usage:
        # Simulation mode (default)
        arm = ArmController(mode='sim')
        
        # Hardware mode
        from xarm_controller.hardware.hiwonder import HiwonderXArm
        arm = ArmController(mode='hardware', hardware=HiwonderXArm(port='COM3'))
        
        # Move to position
        arm.move_to(0.15, 0, 0.1)
        
        # Move relative
        arm.move_relative(dx=0.02)
        
        # Gripper
        arm.gripper.open()
        arm.gripper.close()
    """
    
    def __init__(self, mode='sim', hardware=None, sim_twin=False, urdf_path=None, auto_connect=True):
        """
        Args:
            mode: 'sim' for simulation, 'hardware' for real robot
            hardware: HardwareInterface instance (required for hardware mode)
            sim_twin: Show visualization alongside hardware
            urdf_path: Path to URDF file (uses default if None)
            auto_connect: Connect to hardware automatically
        """
        self.mode = mode
        
        # Load robot model and create IK solver
        self.model = RobotModel(urdf_path)
        self.ik_solver = IKSolver(self.model)
        self.trajectory_gen = TrajectoryGenerator(self.model, self.ik_solver)
        
        # Set up hardware
        if mode == 'sim':
            self.hardware = SimulatedHardware(n_joints=self.model.n_joints)
        elif mode == 'hardware':
            if hardware is None:
                raise ValueError("Must provide hardware interface for hardware mode")
            self.hardware = hardware
        else:
            raise ValueError(f"Unknown mode: {mode}. Use 'sim' or 'hardware'")
        
        # Gripper controller
        self.gripper = GripperController(self.hardware)
        
        # Visualization
        self._visualizer = None
        if sim_twin or mode == 'sim':
            self._setup_visualizer()
        
        # Connect
        if auto_connect:
            self.connect()
    
    def _setup_visualizer(self):
        """Initialize MeshCat visualizer."""
        try:
            from ..viz.visualizer import Visualizer
            self._visualizer = Visualizer(self.model.urdf_path)
            print(f"Visualizer: {self._visualizer.url}")
        except ImportError:
            print("Warning: meshcat not installed, visualization disabled")
    
    # ==================== Connection ====================
    
    def connect(self) -> bool:
        """Connect to hardware."""
        return self.hardware.connect()
    
    def disconnect(self):
        """Disconnect from hardware."""
        self.hardware.disconnect()
    
    @property
    def is_connected(self) -> bool:
        return self.hardware.is_connected()
    
    # ==================== Position Queries ====================
    
    def get_joint_positions(self) -> np.ndarray:
        """Get current joint angles in radians."""
        return self.hardware.get_joint_positions()
    
    def get_ee_position(self) -> np.ndarray:
        """Get current end-effector position [x, y, z]."""
        q = self.get_joint_positions()
        pos, _ = self.model.forward_kinematics(q)
        return pos
    
    # ==================== Motion Commands ====================
    
    def move_to(self, x=None, y=None, z=None, position=None, speed=1.0, wait=True) -> bool:
        """
        Move end-effector to target position.
        
        Args:
            x, y, z: Target coordinates (use all three)
            position: Alternative: [x, y, z] array
            speed: Movement speed (0.0 to 1.0)
            wait: Wait for motion to complete
            
        Returns:
            True if successful
        """
        # Parse target position
        if position is not None:
            target = np.asarray(position).flatten()
        elif x is not None and y is not None and z is not None:
            target = np.array([x, y, z])
        else:
            raise ValueError("Provide either position=[x,y,z] or x=, y=, z=")
        
        # Solve IK
        q_current = self.get_joint_positions()
        q_target, success, error = self.ik_solver.solve(target, q_current)
        
        if not success and error > 0.01:
            print(f"IK failed: error = {error:.4f} m")
            return False
        
        # Execute motion
        return self._execute_motion(q_target, speed, wait)
    
    def move_relative(self, dx=0, dy=0, dz=0, speed=1.0, wait=True) -> bool:
        """
        Move relative to current position.
        
        Args:
            dx, dy, dz: Displacement in meters
        """
        current = self.get_ee_position()
        target = current + np.array([dx, dy, dz])
        return self.move_to(position=target, speed=speed, wait=wait)
    
    def move_joints(self, positions, speed=1.0, wait=True) -> bool:
        """
        Move directly to joint positions.
        
        Args:
            positions: Target joint angles in radians
        """
        positions = np.asarray(positions).flatten()
        positions = self.model.clamp_joints(positions)
        return self._execute_motion(positions, speed, wait)
    
    def home(self, speed=0.5) -> bool:
        """Move to home position (all joints at zero)."""
        return self.move_joints(np.zeros(self.model.n_joints), speed)
    
    # ==================== Trajectory Commands ====================
    
    def follow_trajectory(self, waypoints, durations=None, speed=1.0) -> bool:
        """
        Follow a path through multiple waypoints.
        
        Args:
            waypoints: List of [x, y, z] positions
            durations: Time for each segment (auto if None)
            speed: Speed multiplier
        """
        trajectory = self.trajectory_gen.waypoint_trajectory(waypoints, durations)
        return self._execute_trajectory(trajectory, speed)
    
    def follow_linear(self, end_position, duration=1.0, speed=1.0) -> bool:
        """
        Move in a straight line to target.
        
        Args:
            end_position: Target [x, y, z]
            duration: Motion time in seconds
        """
        start = self.get_ee_position()
        trajectory = self.trajectory_gen.linear_trajectory(start, end_position, duration)
        return self._execute_trajectory(trajectory, speed)
    
    def follow_circular(self, center, radius, plane='xy', duration=2.0) -> bool:
        """
        Execute circular motion.
        
        Args:
            center: Circle center [x, y, z]
            radius: Circle radius in meters
            plane: 'xy', 'xz', or 'yz'
        """
        trajectory = self.trajectory_gen.circular_trajectory(center, radius, plane, duration=duration)
        return self._execute_trajectory(trajectory, 1.0)
    
    # ==================== Internal ====================
    
    def _execute_motion(self, q_target, speed, wait) -> bool:
        """Send joint command and optionally wait."""
        success = self.hardware.set_joint_positions(q_target, speed)
        
        # Update visualization
        if self._visualizer:
            self._visualizer.display(q_target)
        
        # Wait for motion
        if wait:
            time.sleep(0.5 / speed)
        
        return success
    
    def _execute_trajectory(self, trajectory, speed=1.0) -> bool:
        """Execute a list of trajectory points."""
        if not trajectory:
            return True
        
        for i, point in enumerate(trajectory):
            self.hardware.set_joint_positions(point.position, speed)
            
            if self._visualizer:
                self._visualizer.display(point.position)
            
            # Wait until next point
            if i < len(trajectory) - 1:
                dt = (trajectory[i+1].time - point.time) / speed
                time.sleep(max(0.01, dt))
        
        return True
    
    # ==================== Visualization ====================
    
    def show(self):
        """Update visualization with current state."""
        if self._visualizer:
            q = self.get_joint_positions()
            self._visualizer.display(q)
    
    @property
    def viz_url(self) -> Optional[str]:
        """Get visualizer URL."""
        return self._visualizer.url if self._visualizer else None
    
    def add_marker(self, name: str, position, color=[0, 1, 0], radius=0.01):
        """
        Add a sphere marker to the visualization.
        
        Args:
            name: Unique name for the marker
            position: [x, y, z] position in meters
            color: [r, g, b] color (0-1 range)
            radius: Sphere radius in meters
        """
        if self._visualizer:
            self._visualizer.add_marker(name, position, color, radius)
    
    def remove_marker(self, name: str):
        """Remove a marker by name."""
        if self._visualizer:
            self._visualizer.remove_marker(name)
    
    def clear_markers(self):
        """Remove all markers from visualization."""
        if self._visualizer:
            self._visualizer.clear_markers()
