"""
Hiwonder xArm1S Hardware Driver.

Communicates with the robot via serial port or USB HID.
"""
import numpy as np
from typing import List, Optional
from .base import HardwareInterface


class HiwonderXArm(HardwareInterface):
    """
    Driver for Hiwonder xArm1S robot arm.
    
    Servo mapping:
        1: Base rotation
        2: Shoulder
        3: Elbow
        4: Wrist pitch
        5: Wrist rotation
        6: Gripper
    
    Usage:
        # Serial connection (Linux)
        hw = HiwonderXArm(port='/dev/ttyUSB0')
        
        # Serial connection (Windows)
        hw = HiwonderXArm(port='COM3')
        
        # USB HID connection
        hw = HiwonderXArm(port='USB')
        
        hw.connect()
        hw.set_joint_positions([0, 0.5, -0.5, 0.3, 0])
    """
    
    # Protocol constants
    SIGNATURE = 0x55
    CMD_MOVE = 0x03
    CMD_BATTERY = 0x0f
    CMD_STOP = 0x14
    CMD_READ_POSITION = 0x15
    
    # Servo IDs
    ARM_SERVOS = [1, 2, 3, 4, 5]
    GRIPPER_SERVO = 6
    
    def __init__(self, port='/dev/ttyUSB0', debug=False):
        """
        Args:
            port: Serial port name or 'USB' for HID mode
            debug: Print debug messages
        """
        self._port = port
        self._debug = debug
        self._device = None
        self._is_serial = False
        self._connected = False
        
        # Cached positions
        self._joint_positions = np.zeros(5)
        self._gripper_position = 1.0
        
        # Default move time in milliseconds
        self._move_duration = 500
    
    # ==================== Connection ====================
    
    def connect(self) -> bool:
        """Connect to the xArm."""
        try:
            if self._port.startswith('COM') or self._port.startswith('/dev/'):
                # Serial connection
                import serial
                self._device = serial.Serial(self._port, 9600, timeout=1)
                self._is_serial = True
            elif self._port.startswith('USB'):
                # USB HID connection
                import hid
                self._device = hid.device()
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
    
    def disconnect(self):
        """Disconnect from the xArm."""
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
        """Read current joint positions in radians."""
        if not self._connected:
            raise RuntimeError("Not connected")
        self._read_all_positions()
        return self._joint_positions.copy()
    
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        """Move arm to joint positions (radians)."""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        positions = np.asarray(positions).flatten()
        if len(positions) != 5:
            raise ValueError(f"Expected 5 joints, got {len(positions)}")
        
        # Calculate move duration based on speed
        duration = int(self._move_duration / max(0.1, min(1.0, speed)))
        
        # Convert radians to servo positions and send
        servo_commands = []
        for i, radians in enumerate(positions):
            servo_id = self.ARM_SERVOS[i]
            servo_pos = self._radians_to_servo(radians)
            servo_commands.append((servo_id, servo_pos))
        
        self._send_servo_positions(servo_commands, duration)
        self._joint_positions = positions.copy()
        return True
    
    # ==================== Gripper Control ====================
    
    def get_gripper_position(self) -> float:
        """Get gripper position (0=closed, 1=open)."""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        servo_pos = self._read_servo_position(self.GRIPPER_SERVO)
        self._gripper_position = 1.0 - (servo_pos / 1000.0)
        return self._gripper_position
    
    def set_gripper_position(self, position: float) -> bool:
        """Set gripper position (0=closed, 1=open)."""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        position = np.clip(position, 0.0, 1.0)
        servo_pos = int((1.0 - position) * 1000)
        
        self._send_servo_positions([(self.GRIPPER_SERVO, servo_pos)], duration=300)
        self._gripper_position = position
        return True
    
    # ==================== Utility ====================
    
    def get_battery_voltage(self) -> float:
        """Read battery voltage in volts."""
        if not self._connected:
            raise RuntimeError("Not connected")
        
        self._send_command(self.CMD_BATTERY)
        data = self._receive_response(self.CMD_BATTERY)
        
        if data and len(data) >= 2:
            return (data[1] * 256 + data[0]) / 1000.0
        return 0.0
    
    def servo_off(self):
        """Turn off all servos (allows manual positioning)."""
        if not self._connected:
            return
        data = bytearray([6, 1, 2, 3, 4, 5, 6])
        self._send_command(self.CMD_STOP, data)
    
    # ==================== Low-Level Protocol ====================
    
    def _read_all_positions(self):
        """Read positions of all arm servos."""
        for i, servo_id in enumerate(self.ARM_SERVOS):
            servo_pos = self._read_servo_position(servo_id)
            self._joint_positions[i] = self._servo_to_radians(servo_pos)
    
    def _read_servo_position(self, servo_id: int) -> int:
        """Read single servo position (0-1000)."""
        data = bytearray([1, servo_id])
        self._send_command(self.CMD_READ_POSITION, data)
        
        response = self._receive_response(self.CMD_READ_POSITION)
        if response and len(response) >= 4:
            return response[3] * 256 + response[2]
        return 500  # Default center
    
    def _send_servo_positions(self, servos: List[tuple], duration: int):
        """
        Send position commands to multiple servos.
        
        Args:
            servos: List of (servo_id, position) tuples
            duration: Move time in milliseconds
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
        
        self._send_command(self.CMD_MOVE, data)
    
    def _send_command(self, cmd: int, data: bytearray = None):
        """Send a command packet to the device."""
        if data is None:
            data = bytearray()
        
        if self._debug:
            print(f"[TX] cmd={cmd:02x} data={data.hex()}")
        
        if self._is_serial:
            packet = bytearray([self.SIGNATURE, self.SIGNATURE, len(data) + 2, cmd])
            packet.extend(data)
            self._device.flush()
            self._device.write(packet)
        else:
            # USB HID needs leading zero
            packet = bytearray([0, self.SIGNATURE, self.SIGNATURE, len(data) + 2, cmd])
            packet.extend(data)
            self._device.write(packet)
    
    def _receive_response(self, cmd: int) -> Optional[bytearray]:
        """Receive response packet from device."""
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
            response = self._device.read(64, 50)
            if response and response[0] == self.SIGNATURE and response[1] == self.SIGNATURE and response[3] == cmd:
                length = response[2]
                data = bytearray(response[4:4 + length])
                if self._debug:
                    print(f"[RX] {data.hex()}")
                return data
        
        return None
    
    # ==================== Unit Conversion ====================
    
    def _servo_to_radians(self, position: int) -> float:
        """Convert servo position (0-1000) to radians."""
        degrees = -125.0 + (position / 1000.0) * 250.0
        return np.radians(degrees)
    
    def _radians_to_servo(self, radians: float) -> int:
        """Convert radians to servo position (0-1000)."""
        degrees = np.degrees(radians)
        degrees = np.clip(degrees, -125.0, 125.0)
        return int((degrees + 125.0) / 250.0 * 1000)
