"""
Arm Controller - Main interface for controlling xArm
"""
import numpy as np
import time
from typing import Optional, List, Union, Tuple

from ..core.robot_model import RobotModel
from ..core.ik_solver import IKSolver
from ..core.trajectory import TrajectoryGenerator, TrajectoryPoint
from ..hardware.base import HardwareInterface
from ..hardware.sim import SimulatedHardware
from .gripper import GripperController


class ArmController:
    """
    Main arm controller with IK, trajectory generation, and hardware control
    
    Example:
        # Simulation mode
        arm = ArmController(mode='sim')
        
        # Hardware mode
        arm = ArmController(mode='hardware', hardware=MyHardware())
        
        # Hardware with sim twin visualization
        arm = ArmController(mode='hardware', hardware=MyHardware(), sim_twin=True)
        
        # Move to position
        arm.move_to(0.15, 0, 0.1)
        arm.move_to(x=0.15, y=0, z=0.1)
        arm.move_to([0.15, 0, 0.1])
        
        # Move relative
        arm.move_relative(dx=0.02)
        
        # Joint control
        arm.move_joints([0, 0.5, -0.5, 0.3, 0])
        
        # Trajectory
        arm.follow_trajectory(waypoints)
        
        # Gripper
        arm.gripper.open()
        arm.gripper.close()
    """
    
    def __init__(self, 
                 mode: str = 'sim',
                 hardware: HardwareInterface = None,
                 sim_twin: bool = False,
                 urdf_path: str = None,
                 auto_connect: bool = True):
        """
        Initialize arm controller
        
        Args:
            mode: 'sim' for simulation, 'hardware' for real robot
            hardware: HardwareInterface instance (required for hardware mode)
            sim_twin: Enable visualization alongside hardware
            urdf_path: Path to URDF file
            auto_connect: Automatically connect to hardware
        """
        self.mode = mode
        self.sim_twin = sim_twin
        
        # Initialize model and IK
        self.model = RobotModel(urdf_path)
        self.ik_solver = IKSolver(self.model)
        self.trajectory_gen = TrajectoryGenerator(self.model, self.ik_solver)
        
        # Hardware setup
        if mode == 'sim':
            self.hardware = SimulatedHardware(n_joints=self.model.n_joints)
        elif mode == 'hardware':
            if hardware is None:
                raise ValueError("Hardware interface required for hardware mode")
            self.hardware = hardware
        else:
            raise ValueError(f"Unknown mode: {mode}. Use 'sim' or 'hardware'")
        
        # Gripper controller
        self.gripper = GripperController(self.hardware)
        
        # Visualization
        self._visualizer = None
        if sim_twin or mode == 'sim':
            self._init_visualizer()
        
        # Connect
        if auto_connect:
            self.connect()
    
    def _init_visualizer(self):
        """Initialize MeshCat visualizer"""
        try:
            from ..viz.visualizer import Visualizer
            self._visualizer = Visualizer(self.model.urdf_path)
            print(f"Visualizer: {self._visualizer.url}")
        except ImportError:
            print("Warning: meshcat not installed, visualization disabled")
            self._visualizer = None
    
    def connect(self) -> bool:
        """Connect to hardware"""
        return self.hardware.connect()
    
    def disconnect(self) -> None:
        """Disconnect from hardware"""
        self.hardware.disconnect()
    
    @property
    def is_connected(self) -> bool:
        return self.hardware.is_connected()
    
    # ==================== Position Queries ====================
    
    def get_joint_positions(self) -> np.ndarray:
        """Get current joint positions"""
        return self.hardware.get_joint_positions()
    
    def get_ee_position(self) -> np.ndarray:
        """Get current end effector position [x, y, z]"""
        q = self.get_joint_positions()
        pos, _ = self.model.forward_kinematics(q)
        return pos
    
    def get_ee_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Get current end effector pose (position, rotation)"""
        q = self.get_joint_positions()
        return self.model.forward_kinematics(q)
    
    # ==================== Motion Commands ====================
    
    def move_to(self, x: float = None, y: float = None, z: float = None,
                position: np.ndarray = None,
                speed: float = 1.0,
                wait: bool = True) -> bool:
        """
        Move end effector to target position using IK
        
        Args:
            x, y, z: Target position components
            position: Target position as array [x, y, z]
            speed: Movement speed (0.0 to 1.0)
            wait: Wait for motion to complete
            
        Returns:
            success: Whether motion completed successfully
        """
        # Parse position
        if position is not None:
            target = np.asarray(position).flatten()
        elif x is not None and y is not None and z is not None:
            target = np.array([x, y, z])
        else:
            raise ValueError("Provide either position=[x,y,z] or x=, y=, z=")
        
        # Get current joints for IK seed
        q_current = self.get_joint_positions()
        
        # Solve IK
        q_target, success, error = self.ik_solver.solve(target, q_current)
        
        if not success and error > 0.01:
            print(f"IK failed: error={error:.4f}m")
            return False
        
        # Execute motion
        return self._execute_motion(q_target, speed, wait)
    
    def move_relative(self, dx: float = 0, dy: float = 0, dz: float = 0,
                      speed: float = 1.0, wait: bool = True) -> bool:
        """
        Move relative to current position
        
        Args:
            dx, dy, dz: Relative displacement in meters
            speed: Movement speed
            wait: Wait for completion
        """
        current = self.get_ee_position()
        target = current + np.array([dx, dy, dz])
        return self.move_to(position=target, speed=speed, wait=wait)
    
    def move_joints(self, positions: np.ndarray,
                    speed: float = 1.0,
                    wait: bool = True) -> bool:
        """
        Move to joint positions directly
        
        Args:
            positions: Target joint positions in radians
            speed: Movement speed
            wait: Wait for completion
        """
        positions = np.asarray(positions).flatten()
        positions = self.model.clamp_joints(positions)
        return self._execute_motion(positions, speed, wait)
    
    def home(self, speed: float = 0.5) -> bool:
        """Move to home position (all joints zero)"""
        return self.move_joints(np.zeros(self.model.n_joints), speed)
    
    # ==================== Trajectory Execution ====================
    
    def follow_trajectory(self, waypoints: List[np.ndarray],
                          durations: List[float] = None,
                          speed: float = 1.0) -> bool:
        """
        Follow trajectory through Cartesian waypoints
        
        Args:
            waypoints: List of [x, y, z] positions
            durations: Time for each segment (auto if None)
            speed: Speed multiplier
        """
        trajectory = self.trajectory_gen.waypoint_trajectory(waypoints, durations)
        return self._execute_trajectory(trajectory, speed)
    
    def follow_linear(self, end_position: np.ndarray,
                      duration: float = 1.0,
                      speed: float = 1.0) -> bool:
        """
        Move in straight line to target position
        
        Args:
            end_position: Target [x, y, z]
            duration: Motion duration
            speed: Speed multiplier
        """
        start = self.get_ee_position()
        trajectory = self.trajectory_gen.linear_trajectory(
            start, end_position, duration
        )
        return self._execute_trajectory(trajectory, speed)
    
    def follow_circular(self, center: np.ndarray, radius: float,
                        plane: str = 'xy', duration: float = 2.0) -> bool:
        """
        Execute circular motion
        
        Args:
            center: Circle center [x, y, z]
            radius: Circle radius
            plane: 'xy', 'xz', or 'yz'
            duration: Total time
        """
        trajectory = self.trajectory_gen.circular_trajectory(
            center, radius, plane, duration=duration
        )
        return self._execute_trajectory(trajectory, 1.0)
    
    # ==================== Internal Methods ====================
    
    def _execute_motion(self, q_target: np.ndarray,
                        speed: float, wait: bool) -> bool:
        """Execute motion to target joint positions"""
        success = self.hardware.set_joint_positions(q_target, speed)
        
        if self._visualizer:
            self._visualizer.display(q_target)
        
        if wait:
            # Simple wait - could be improved with actual motion monitoring
            time.sleep(0.5 / speed)
        
        return success
    
    def _execute_trajectory(self, trajectory: List[TrajectoryPoint],
                            speed: float = 1.0) -> bool:
        """Execute a trajectory"""
        if not trajectory:
            return True
        
        for i, point in enumerate(trajectory):
            self.hardware.set_joint_positions(point.position, speed)
            
            if self._visualizer:
                self._visualizer.display(point.position)
            
            # Wait for next point
            if i < len(trajectory) - 1:
                dt = (trajectory[i+1].time - point.time) / speed
                time.sleep(max(0.01, dt))
        
        return True
    
    # ==================== Visualization ====================
    
    def show(self) -> None:
        """Update visualization with current state"""
        if self._visualizer:
            q = self.get_joint_positions()
            self._visualizer.display(q)
    
    def add_marker(self, name: str, position: List[float],
                   color: List[float] = [0, 1, 0]) -> None:
        """Add visualization marker"""
        if self._visualizer:
            self._visualizer.add_marker(name, position, color)
    
    @property
    def viz_url(self) -> Optional[str]:
        """Get visualizer URL"""
        if self._visualizer:
            return self._visualizer.url
        return None
