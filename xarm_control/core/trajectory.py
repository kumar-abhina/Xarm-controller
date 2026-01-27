"""
Trajectory Generation - Linear, joint-space, and spline trajectories
"""
import numpy as np
from typing import List, Tuple, Optional
from dataclasses import dataclass

from .robot_model import RobotModel
from .ik_solver import IKSolver


@dataclass
class TrajectoryPoint:
    """Single point in a trajectory"""
    position: np.ndarray  # Joint positions
    velocity: np.ndarray = None  # Joint velocities
    time: float = 0.0  # Time from start


class TrajectoryGenerator:
    """
    Generate trajectories for the arm
    
    Example:
        traj = TrajectoryGenerator()
        
        # Joint space trajectory
        points = traj.joint_trajectory(q_start, q_end, duration=2.0)
        
        # Cartesian linear trajectory
        points = traj.linear_trajectory([0.1, 0, 0.1], [0.15, 0, 0.1])
        
        # Multi-waypoint trajectory
        waypoints = [[0.1, 0, 0.1], [0.15, 0.05, 0.1], [0.15, -0.05, 0.1]]
        points = traj.waypoint_trajectory(waypoints)
    """
    
    def __init__(self, model: RobotModel = None, ik_solver: IKSolver = None):
        self.model = model or RobotModel()
        self.ik_solver = ik_solver or IKSolver(self.model)
        self.default_dt = 0.02  # 50 Hz
    
    def joint_trajectory(self, q_start: np.ndarray, q_end: np.ndarray,
                         duration: float = 1.0, dt: float = None) -> List[TrajectoryPoint]:
        """
        Generate smooth joint-space trajectory
        
        Args:
            q_start: Start joint positions
            q_end: End joint positions
            duration: Total time (seconds)
            dt: Time step (uses default if None)
            
        Returns:
            List of TrajectoryPoints
        """
        if dt is None:
            dt = self.default_dt
        
        q_start = np.asarray(q_start).flatten()
        q_end = np.asarray(q_end).flatten()
        
        n_steps = int(duration / dt) + 1
        trajectory = []
        
        for i in range(n_steps):
            t = i * dt
            s = t / duration  # Normalized time [0, 1]
            
            # Smooth quintic interpolation
            s = 10*s**3 - 15*s**4 + 6*s**5
            s_dot = (30*s**2 - 60*s**3 + 30*s**4) / duration
            
            q = q_start + s * (q_end - q_start)
            q_dot = s_dot * (q_end - q_start)
            
            trajectory.append(TrajectoryPoint(
                position=q,
                velocity=q_dot,
                time=t
            ))
        
        return trajectory
    
    def linear_trajectory(self, start_pos: np.ndarray, end_pos: np.ndarray,
                          duration: float = 1.0, dt: float = None,
                          q_init: np.ndarray = None) -> List[TrajectoryPoint]:
        """
        Generate Cartesian linear trajectory (straight line in task space)
        
        Args:
            start_pos: Start position [x, y, z]
            end_pos: End position [x, y, z]
            duration: Total time
            dt: Time step
            q_init: Initial joint configuration for IK
            
        Returns:
            List of TrajectoryPoints
        """
        if dt is None:
            dt = self.default_dt
        
        start_pos = np.asarray(start_pos).flatten()
        end_pos = np.asarray(end_pos).flatten()
        
        n_steps = int(duration / dt) + 1
        trajectory = []
        
        q_current = q_init if q_init is not None else self.model.home_configuration()
        
        for i in range(n_steps):
            t = i * dt
            s = t / duration
            
            # Smooth interpolation
            s = 10*s**3 - 15*s**4 + 6*s**5
            
            # Interpolate position
            pos = start_pos + s * (end_pos - start_pos)
            
            # Solve IK
            q, success, _ = self.ik_solver.solve(pos, q_current)
            
            if success:
                q_current = q
            
            trajectory.append(TrajectoryPoint(
                position=q_current.copy(),
                time=t
            ))
        
        return trajectory
    
    def waypoint_trajectory(self, waypoints: List[np.ndarray],
                            durations: List[float] = None,
                            dt: float = None) -> List[TrajectoryPoint]:
        """
        Generate trajectory through multiple Cartesian waypoints
        
        Args:
            waypoints: List of [x, y, z] positions
            durations: Time for each segment (auto-calculated if None)
            dt: Time step
            
        Returns:
            List of TrajectoryPoints
        """
        if len(waypoints) < 2:
            raise ValueError("Need at least 2 waypoints")
        
        if durations is None:
            # Auto-calculate based on distance
            durations = []
            for i in range(len(waypoints) - 1):
                dist = np.linalg.norm(
                    np.array(waypoints[i+1]) - np.array(waypoints[i])
                )
                durations.append(max(0.5, dist / 0.1))  # 0.1 m/s default speed
        
        trajectory = []
        q_current = None
        total_time = 0.0
        
        for i in range(len(waypoints) - 1):
            segment = self.linear_trajectory(
                waypoints[i], waypoints[i+1],
                duration=durations[i],
                dt=dt,
                q_init=q_current
            )
            
            # Offset times and append
            for point in segment:
                point.time += total_time
                trajectory.append(point)
            
            total_time += durations[i]
            q_current = segment[-1].position
        
        return trajectory
    
    def circular_trajectory(self, center: np.ndarray, radius: float,
                            plane: str = 'xy', n_points: int = 50,
                            duration: float = 2.0) -> List[TrajectoryPoint]:
        """
        Generate circular trajectory
        
        Args:
            center: Center point [x, y, z]
            radius: Circle radius
            plane: 'xy', 'xz', or 'yz'
            n_points: Number of points
            duration: Total time
            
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
            
            trajectory.append(TrajectoryPoint(
                position=q_current.copy() if q_current is not None else self.model.home_configuration(),
                time=t
            ))
        
        return trajectory
