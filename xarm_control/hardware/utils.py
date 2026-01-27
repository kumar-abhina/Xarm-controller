"""
Hardware Utilities
"""
import sys
from typing import List, Optional


def list_serial_ports() -> List[str]:
    """
    List available serial ports
    
    Returns:
        List of port names
    """
    try:
        import serial.tools.list_ports
        ports = serial.tools.list_ports.comports()
        return [p.device for p in ports]
    except ImportError:
        print("pyserial not installed")
        return []


def find_xarm_port() -> Optional[str]:
    """
    Try to find xArm serial port automatically
    
    Returns:
        Port name if found, None otherwise
    """
    try:
        import serial.tools.list_ports
        ports = serial.tools.list_ports.comports()
        
        for port in ports:
            # Check for common xArm identifiers
            desc = (port.description or '').lower()
            hwid = (port.hwid or '').lower()
            
            if any(x in desc for x in ['ch340', 'usb serial', 'uart']):
                return port.device
            if any(x in hwid for x in ['1a86:7523', '0483:5750']):
                return port.device
        
        # Fallback: return first USB serial port
        for port in ports:
            if 'usb' in port.device.lower() or 'acm' in port.device.lower():
                return port.device
        
        return None
    except ImportError:
        return None


def print_ports():
    """Print all available serial ports with details"""
    try:
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        
        if not ports:
            print("No serial ports found")
            return
        
        print(f"Found {len(ports)} serial port(s):\n")
        for port in ports:
            print(f"  {port.device}")
            print(f"    Description: {port.description}")
            print(f"    HWID: {port.hwid}")
            print()
    except ImportError:
        print("pyserial not installed. Run: pip install pyserial")


def test_connection(port: str) -> bool:
    """
    Test if xArm is connected on given port
    
    Args:
        port: Serial port to test
        
    Returns:
        True if xArm responds
    """
    from .hiwonder import HiwonderXArm
    
    try:
        hw = HiwonderXArm(port=port)
        if hw.connect():
            voltage = hw.get_battery_voltage()
            hw.disconnect()
            if voltage > 0:
                print(f"✓ xArm found on {port} (battery: {voltage:.2f}V)")
                return True
        return False
    except Exception as e:
        print(f"✗ {port}: {e}")
        return False


def auto_connect():
    """
    Automatically find and connect to xArm
    
    Returns:
        HiwonderXArm instance if found, None otherwise
    """
    from .hiwonder import HiwonderXArm
    
    # Try to find port
    port = find_xarm_port()
    
    if port is None:
        print("No xArm port found. Available ports:")
        print_ports()
        return None
    
    print(f"Trying {port}...")
    hw = HiwonderXArm(port=port)
    
    if hw.connect():
        voltage = hw.get_battery_voltage()
        print(f"✓ Connected to xArm on {port} (battery: {voltage:.2f}V)")
        return hw
    else:
        print(f"✗ Failed to connect on {port}")
        return None


if __name__ == "__main__":
    print("=== Serial Port Scanner ===\n")
    print_ports()
    
    print("\n=== Auto-detect xArm ===")
    port = find_xarm_port()
    if port:
        print(f"Likely xArm port: {port}")
        print("\nTesting connection...")
        test_connection(port)
    else:
        print("Could not auto-detect xArm port")
