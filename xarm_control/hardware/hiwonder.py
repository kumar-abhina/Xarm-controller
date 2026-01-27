"""
Hiwonder xArm1S Hardware Interface

Direct integration of Hiwonder serial protocol.
"""
import numpy as np
import time
from typing import Optional, List, Union

from .base import HardwareInterface


class HiwonderXArm(HardwareInterface):
    """
    Hardware interface for Hiwonder xArm1S
    
    Servo mapping:
        - Servo 1: Base rotation
        - Servo 2: Shoulder
        - Servo 3: Elbow
        - Servo 4: Wrist pitch
        - Servo 5: Wrist rotation
        - Servo 6: Gripper
    
    Example:
        from xarm_control.hardware.hiwonder import HiwonderXArm
        from xarm_control import ArmController
        
        hw = HiwonderXArm(port='/dev/ttyUSB0')  # Linux
        hw = HiwonderXArm(port='COM3')  # Windows
        hw = HiwonderXArm(port='USB')  # USB HID
        
        arm = ArmController(mode='hardware', hardware=hw, sim_twin=True)
        arm.move_to(0.15, 0, 0.1)
    """
    
    # Protocol constants
    SIGNATURE = 0x55
    CMD_SERVO_MOVE = 0x03
    CMD_GET_BATTERY_VOLTAGE = 0x0f
    CMD_SERVO_STOP = 0x14
    CMD_GET_SERVO_POSITION = 0x15
    
    # Servo IDs
    SERVO_BASE = 1
    SERVO_SHOULDER = 2
    SERVO_ELBOW = 3
    SERVO_WRIST_PITCH = 4
    SERVO_WRIST_ROTATION = 5
    SERVO_GRIPPER = 6
    ARM_SERVOS = [1, 2, 3, 4, 5]
    
    def __init__(self, port: str = '/dev/ttyUSB0', debug: bool = False):
        """
        Initialize Hiwonder xArm
        
        Args:
            port: Serial port or 'USB' for HID mode
                  Linux: '/dev/ttyUSB0', '/dev/ttyACM0'
                  Windows: 'COM3', 'COM4', etc.
                  USB HID: 'USB' or 'USB<serial_number>'
            debug: Enable debug output
        """
        self._port = port
        self._debug = debug
        self._device = None
        self._is_serial = False
        self._connected = False
        
        # Position cache
        self._joint_positions = np.zeros(5)
        self._gripper_position = 1.0
        
        # Default move duration (ms)
        self._default_duration = 500
    
    def connect(self) -> bool:
        """Connect to the xArm"""
        try:
            if self._port.startswith('COM') or self._port.startswith('/dev/'):
                import serial
                self._device = serial.Serial(self._port, 9600, timeout=1)
                self._is_serial = True
            elif self._port.startswith('USB'):
                import hid
                self._device = hid.device()
                serial_number = self._port[3:] if len(self._port) > 3 else None
                if serial_number:
                    self._device.open(0x0483, 0x5750, serial_number)
                else:
                    self._device.open(0x0483, 0x5750)
                self._device.set_nonblocking(1)
                self._is_serial = False
            else:
                raise ValueError(f"Invalid port: {self._port}")
            
            self._connected = True
            self._read_all_positions()
            
            if self._debug:
                print(f"[HiwonderXArm] Connected on {self._port}")
            return True
            
        except Exception as e:
            print(f"[HiwonderXArm] Connection failed: {e}")
            self._connected = False
            return False
    
    def disconnect(self) -> None:
        """Disconnect from the xArm"""
        if self._device:
            if self._is_serial:
                self._device.close()
            self._device = None
        self._connected = False
        if self._debug:
            print("[HiwonderXArm] Disconnected")
    
    def is_connected(self) -> bool:
        return self._connected
    
    @property
    def n_joints(self) -> int:
        return 5
    
    # ==================== Joint Control ====================
    
    def get_joint_positions(self) -> np.ndarray:
        """Get current joint positions in radians"""
        if not self._connected:
            raise RuntimeError("Not connected")
        self._read_all_positions()
        return self._joint_positions.copy()
    
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        """
        Set joint positions in radians
        
        Args:
            positions: Target positions (5 joints) in radians
            speed: Speed factor (0.1 to 1.0)
        """
        if not self._connected:
            raise RuntimeError("Not connected")
        
        positions = np.asarray(positions).flatten()
        if len(positions) != 5:
            raise ValueError(f"Expected 5 joints, got {len(positions)}")
        
        # Calculate duration based on speed
        duration = int(self._default_duration / max(0.1, min(1.0, speed)))
        
        # Build servo commands
        servo_data = []
        for i, rad in enumerate(positions):
            servo_id = self.ARM_SERVOS[i]
            pos = self._radians_to_position(rad)
            servo_data.append((servo_id, pos))
        
        self._set_servo_positions(servo_data, duration)
        self._joint_positions = positions.copy()
        return True
    
    # ==================== Gripper Control ====================
    
    def get_gripper_position(self) -> float:
        """Get gripper position (0=closed, 1=open)"""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        pos = self._get_servo_position(self.SERVO_GRIPPER)
        self._gripper_position = 1.0 - (pos / 1000.0)
        return self._gripper_position
    
    def set_gripper_position(self, position: float) -> bool:
        """Set gripper position (0=closed, 1=open)"""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        position = np.clip(position, 0.0, 1.0)
        servo_pos = int((1.0 - position) * 1000)
        
        self._set_servo_positions([(self.SERVO_GRIPPER, servo_pos)], duration=300)
        self._gripper_position = position
        return True
    
    # ==================== Utility Methods ====================
    
    def servo_off(self, servos: List[int] = None) -> None:
        """Turn off servos for manual positioning"""
        if not self._connected:
            return
        
        if servos is None:
            data = bytearray([6, 1, 2, 3, 4, 5, 6])
        else:
            data = bytearray([len(servos)] + servos)
        
        self._send(self.CMD_SERVO_STOP, data)
    
    def get_battery_voltage(self) -> float:
        """Get battery voltage in volts"""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        self._send(self.CMD_GET_BATTERY_VOLTAGE)
        data = self._recv(self.CMD_GET_BATTERY_VOLTAGE)
        
        if data and len(data) >= 2:
            return (data[1] * 256 + data[0]) / 1000.0
        return 0.0
    
    def set_move_duration(self, duration_ms: int) -> None:
        """Set default move duration in milliseconds"""
        self._default_duration = max(100, duration_ms)
    
    # ==================== Low-Level Protocol ====================
    
    def _set_servo_positions(self, servos: List[tuple], duration: int = 500) -> None:
        """
        Set multiple servo positions
        
        Args:
            servos: List of (servo_id, position) tuples
            duration: Move duration in ms
        """
        data = bytearray([
            len(servos),
            duration & 0xff,
            (duration >> 8) & 0xff
        ])
        
        for servo_id, position in servos:
            position = int(np.clip(position, 0, 1000))
            data.extend([
                servo_id,
                position & 0xff,
                (position >> 8) & 0xff
            ])
        
        self._send(self.CMD_SERVO_MOVE, data)
    
    def _get_servo_position(self, servo_id: int) -> int:
        """Get single servo position (0-1000)"""
        data = bytearray([1, servo_id])
        self._send(self.CMD_GET_SERVO_POSITION, data)
        
        response = self._recv(self.CMD_GET_SERVO_POSITION)
        if response and len(response) >= 4:
            return response[3] * 256 + response[2]
        return 500  # Default center
    
    def _read_all_positions(self) -> None:
        """Read all arm servo positions"""
        for i, servo_id in enumerate(self.ARM_SERVOS):
            pos = self._get_servo_position(servo_id)
            self._joint_positions[i] = self._position_to_radians(pos)
    
    def _send(self, cmd: int, data: bytearray = None) -> None:
        """Send command to device"""
        if data is None:
            data = bytearray()
        
        if self._debug:
            print(f"[TX] cmd={cmd:02x} data={data.hex()}")
        
        if self._is_serial:
            self._device.flush()
            packet = bytearray([self.SIGNATURE, self.SIGNATURE, len(data) + 2, cmd])
            packet.extend(data)
            self._device.write(packet)
        else:
            # USB HID
            packet = bytearray([0, self.SIGNATURE, self.SIGNATURE, len(data) + 2, cmd])
            packet.extend(data)
            self._device.write(packet)
    
    def _recv(self, cmd: int) -> Optional[bytearray]:
        """Receive response from device"""
        if self._is_serial:
            header = self._device.read(4)
            if len(header) < 4:
                return None
            
            if header[0] == self.SIGNATURE and header[1] == self.SIGNATURE and header[3] == cmd:
                length = header[2]
                data = bytearray(self._device.read(length))
                
                if self._debug:
                    print(f"[RX] {data.hex()}")
                return data
        else:
            # USB HID
            response = self._device.read(64, 50)
            if response and response[0] == self.SIGNATURE and response[1] == self.SIGNATURE and response[3] == cmd:
                length = response[2]
                data = bytearray(response[4:4 + length])
                
                if self._debug:
                    print(f"[RX] {data.hex()}")
                return data
        
        return None
    
    # ==================== Conversion Utilities ====================
    
    def _position_to_radians(self, position: int) -> float:
        """Convert servo position (0-1000) to radians"""
        degrees = -125.0 + (position / 1000.0) * 250.0
        return np.radians(degrees)
    
    def _radians_to_position(self, radians: float) -> int:
        """Convert radians to servo position (0-1000)"""
        degrees = np.degrees(radians)
        degrees = np.clip(degrees, -125.0, 125.0)
        return int((degrees + 125.0) / 250.0 * 1000)
