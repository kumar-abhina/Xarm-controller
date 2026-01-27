"""
Simulated Hardware - For testing without real robot
"""
import numpy as np
import time
from typing import Optional

from .base import HardwareInterface


class SimulatedHardware(HardwareInterface):
    """
    Simulated hardware interface for testing
    
    Example:
        hw = SimulatedHardware()
        hw.connect()
        hw.set_joint_positions([0.1, 0.2, 0.3, 0.4, 0.5])
        print(hw.get_joint_positions())
    """
    
    def __init__(self, n_joints: int = 5, latency: float = 0.0):
        """
        Initialize simulated hardware
        
        Args:
            n_joints: Number of joints
            latency: Simulated command latency (seconds)
        """
        self._n_joints = n_joints
        self._latency = latency
        self._connected = False
        self._joint_positions = np.zeros(n_joints)
        self._gripper_position = 1.0  # Open
        self._joint_limits = {
            'lower': np.array([-2.0, -1.58, -2.0, -1.8, -2.0]),
            'upper': np.array([2.0, 1.58, 2.0, 2.0, 2.0])
        }
    
    def connect(self) -> bool:
        self._connected = True
        print("[SimHardware] Connected")
        return True
    
    def disconnect(self) -> None:
        self._connected = False
        print("[SimHardware] Disconnected")
    
    def is_connected(self) -> bool:
        return self._connected
    
    def get_joint_positions(self) -> np.ndarray:
        if not self._connected:
            raise RuntimeError("Not connected")
        return self._joint_positions.copy()
    
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        if not self._connected:
            raise RuntimeError("Not connected")
        
        positions = np.asarray(positions).flatten()
        
        if len(positions) != self._n_joints:
            raise ValueError(f"Expected {self._n_joints} joints, got {len(positions)}")
        
        # Clamp to limits
        positions = np.clip(
            positions,
            self._joint_limits['lower'],
            self._joint_limits['upper']
        )
        
        # Simulate latency
        if self._latency > 0:
            time.sleep(self._latency)
        
        self._joint_positions = positions
        return True
    
    def get_gripper_position(self) -> float:
        if not self._connected:
            raise RuntimeError("Not connected")
        return self._gripper_position
    
    def set_gripper_position(self, position: float) -> bool:
        if not self._connected:
            raise RuntimeError("Not connected")
        
        self._gripper_position = np.clip(position, 0.0, 1.0)
        
        if self._latency > 0:
            time.sleep(self._latency)
        
        return True
    
    @property
    def n_joints(self) -> int:
        return self._n_joints
