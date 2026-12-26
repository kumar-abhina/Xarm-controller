"""
Trajectory Generation - Creates smooth motion paths.
"""
import numpy as np
from dataclasses import dataclass
from typing import List
from .robot_model import RobotModel
from .ik_solver import IKSolver


@dataclass
class TrajectoryPoint:
    """A single point in a trajectory."""
    position: np.ndarray  # Joint angles
    velocity: np.ndarray = None  # Joint velocities (optional)
    time: float = 0.0  # Time from trajectory start


class TrajectoryGenerator:
    """
    Generates smooth trajectories for the robot arm.
    
    Usage:
        traj = TrajectoryGenerator()
        points = traj.linear_trajectory([0.1, 0, 0.1], [0.15, 0, 0.1])
    """
    
    def __init__(self, model=None, ik_solver=None):
        self.model = model if model else RobotModel()
        self.ik_solver = ik_solver if ik_solver else IKSolver(self.model)
        self.time_step = 0.02  # 50 Hz default
    
    def _smooth_interpolation(self, t):
        """
        Quintic polynomial for smooth acceleration/deceleration.
        
        Maps t in [0,1] to s in [0,1] with zero velocity at endpoints.
        """
        return 10 * t**3 - 15 * t**4 + 6 * t**5
    
    def joint_trajectory(self, start_joints, end_joints, duration=1.0):
        """
        Generate smooth trajectory in joint space.
        
        Args:
            start_joints: Starting joint angles
            end_joints: Ending joint angles
            duration: Time to complete motion
            
        Returns:
            List of TrajectoryPoints
        """
        start = np.asarray(start_joints).flatten()
        end = np.asarray(end_joints).flatten()
        
        n_steps = int(duration / self.time_step) + 1
        trajectory = []
        
        for i in range(n_steps):
            t = i * self.time_step
            s = self._smooth_interpolation(t / duration)
            
            # Interpolate joint positions
            q = start + s * (end - start)
            
            trajectory.append(TrajectoryPoint(position=q, time=t))
        
        return trajectory
    
    def linear_trajectory(self, start_pos, end_pos, duration=1.0, initial_joints=None):
        """
        Generate straight-line trajectory in Cartesian space.
        
        The end-effector moves in a straight line from start to end.
        
        Args:
            start_pos: Starting [x, y, z] position
            end_pos: Ending [x, y, z] position
            duration: Time to complete motion
            initial_joints: Starting joint configuration for IK
            
        Returns:
            List of TrajectoryPoints
        """
        start = np.asarray(start_pos).flatten()
        end = np.asarray(end_pos).flatten()
        
        n_steps = int(duration / self.time_step) + 1
        trajectory = []
        
        # Use initial joints or home position
        q_current = initial_joints if initial_joints is not None else self.model.home_configuration()
        
        for i in range(n_steps):
            t = i * self.time_step
            s = self._smooth_interpolation(t / duration)
            
            # Interpolate Cartesian position
            pos = start + s * (end - start)
            
            # Solve IK for this position
            q, success, _ = self.ik_solver.solve(pos, q_current)
            if success:
                q_current = q
            
            trajectory.append(TrajectoryPoint(position=q_current.copy(), time=t))
        
        return trajectory
    
    def waypoint_trajectory(self, waypoints, durations=None):
        """
        Generate trajectory through multiple waypoints.
        
        Args:
            waypoints: List of [x, y, z] positions
            durations: Time for each segment (auto-calculated if None)
            
        Returns:
            List of TrajectoryPoints
        """
        if len(waypoints) < 2:
            raise ValueError("Need at least 2 waypoints")
        
        # Auto-calculate durations based on distance
        if durations is None:
            durations = []
            for i in range(len(waypoints) - 1):
                dist = np.linalg.norm(np.array(waypoints[i+1]) - np.array(waypoints[i]))
                # Assume 0.1 m/s speed, minimum 0.5 seconds
                durations.append(max(0.5, dist / 0.1))
        
        # Build trajectory segment by segment
        trajectory = []
        q_current = None
        total_time = 0.0
        
        for i in range(len(waypoints) - 1):
            segment = self.linear_trajectory(
                waypoints[i], waypoints[i+1],
                duration=durations[i],
                initial_joints=q_current
            )
            
            # Add time offset and append points
            for point in segment:
                point.time += total_time
                trajectory.append(point)
            
            total_time += durations[i]
            q_current = segment[-1].position
        
        return trajectory
    
    def circular_trajectory(self, center, radius, plane='xy', duration=2.0, n_points=50):
        """
        Generate circular motion trajectory.
        
        Args:
            center: Center point [x, y, z]
            radius: Circle radius in meters
            plane: 'xy', 'xz', or 'yz'
            duration: Time to complete circle
            n_points: Number of points in trajectory
            
        Returns:
            List of TrajectoryPoints
        """
        center = np.asarray(center).flatten()
        trajectory = []
        q_current = None
        
        for i in range(n_points):
            t = i * duration / n_points
            angle = 2 * np.pi * i / n_points
            
            # Calculate position on circle
            pos = center.copy()
            if plane == 'xy':
                pos[0] += radius * np.cos(angle)
                pos[1] += radius * np.sin(angle)
            elif plane == 'xz':
                pos[0] += radius * np.cos(angle)
                pos[2] += radius * np.sin(angle)
            elif plane == 'yz':
                pos[1] += radius * np.cos(angle)
                pos[2] += radius * np.sin(angle)
            
            # Solve IK
            q, success, _ = self.ik_solver.solve(pos, q_current)
            if success:
                q_current = q
            
            if q_current is None:
                q_current = self.model.home_configuration()
            
            trajectory.append(TrajectoryPoint(position=q_current.copy(), time=t))
        
        return trajectory
