# xArm Controller

Easy-to-use IK control for xArm with simulation and hardware support.

![The arm in the simulation, upright and bent](docs/xarm_simulation.png)

The arm is a Hiwonder xArm1S. The simulation shows the arm without the gripper fingers.

## Installation

### Prerequisites

Install system dependencies (Ubuntu/Debian):
```bash
# Pinocchio robotics library
sudo apt install ros-humble-pinocchio
# OR via conda
conda install -c conda-forge pinocchio
```

### Install Package

**Option 1: Development install (recommended)**
```bash
cd xarm_controller
pip install -e .
```

**Option 2: Install with all features**
```bash
pip install -e ".[all]"
```

**Option 3: Install from GitHub**
```bash
pip install git+https://github.com/kumar-abhina/Xarm-controller.git
```

### Optional Dependencies

```bash
# Visualization support (MeshCat)
pip install -e ".[viz]"

# USB HID support (for USB mode)
pip install -e ".[usb]"

# All optional dependencies
pip install -e ".[all]"
```

### Verify Installation

```bash
python -c "from xarm_controller import ArmController; print('OK')"
```

## Quick Start

```python
from xarm_controller import ArmController

# Simulation mode (with visualization)
arm = ArmController(mode='sim')
print(f"Visualizer: {arm.viz_url}")

# Move to position
arm.move_to(x=0.15, y=0, z=0.1)

# Move relative
arm.move_relative(dx=0.02)

# Gripper
arm.gripper.close()
arm.gripper.open()

# Go home
arm.home()
```

## Hardware Mode

```python
from xarm_controller import ArmController, HiwonderXArm

# Connect to Hiwonder xArm1S
hardware = HiwonderXArm(port='/dev/ttyUSB0')  # Linux
# hardware = HiwonderXArm(port='COM3')  # Windows
# hardware = HiwonderXArm(port='USB')  # USB HID mode

# Create controller with sim twin visualization
arm = ArmController(
    mode='hardware',
    hardware=hardware,
    sim_twin=True
)

# Check battery
print(f"Battery: {hardware.get_battery_voltage():.2f}V")

arm.move_to(0.15, 0, 0.1)
arm.gripper.close()

# Disconnect when done
arm.disconnect()
```

## Checking Connection

```python
from xarm_controller import (
    print_ports,
    find_xarm_port,
    test_connection,
    auto_connect
)

# List all serial ports
print_ports()

# Auto-detect xArm port
port = find_xarm_port()
if port:
    print(f"Found xArm on: {port}")

# Test connection on specific port
if test_connection('/dev/ttyUSB0'):
    print("xArm is connected!")

# Auto-connect (finds port and creates HiwonderXArm)
hw = auto_connect()
if hw:
    print(f"Battery: {hw.get_battery_voltage():.2f}V")
```

Or run from command line:
```bash
python examples/08_check_connection.py
```

## Visualization Markers

```python
arm = ArmController(mode='sim')

# Add markers to visualize points
arm.add_marker("target", [0.15, 0, 0.1], color=[1, 0, 0])
arm.add_marker("waypoint", [0.12, 0.05, 0.12], color=[0, 1, 0])

# Remove markers
arm.remove_marker("target")
arm.clear_markers()
```

## Trajectory Generation

```python
from xarm_controller import ArmController

arm = ArmController(mode='sim')

# Follow waypoints
waypoints = [
    [0.12, 0, 0.15],
    [0.15, 0.05, 0.10],
    [0.15, -0.05, 0.10],
]
arm.follow_trajectory(waypoints)

# Linear motion
arm.follow_linear([0.18, 0, 0.08], duration=2.0)

# Circular motion
arm.follow_circular(center=[0.14, 0, 0.12], radius=0.04, plane='xy')
```

## Examples

```bash
# Simulation examples
python examples/01_basic_sim.py          # Basic movements
python examples/02_gripper_sim.py        # Pick and place
python examples/03_trajectory_sim.py     # Trajectories
python examples/04_joint_control_sim.py  # Direct joint control

# Hardware examples
python examples/04_hardware_basic.py     # Basic hardware control
python examples/05_hardware_trajectory.py # Hardware trajectories
python examples/06_hardware_pick_place.py # Hardware pick & place
python examples/07_interactive.py        # Interactive control
python examples/08_check_connection.py   # Connection checker
```

## API Reference

### ArmController

| Method | Description |
|--------|-------------|
| `move_to(x, y, z)` | Move EE to position using IK |
| `move_relative(dx, dy, dz)` | Move relative to current position |
| `move_joints(positions)` | Direct joint control (radians) |
| `home()` | Move to home position |
| `follow_trajectory(waypoints)` | Follow Cartesian waypoints |
| `follow_linear(end_pos, duration)` | Straight line motion |
| `follow_circular(center, radius, plane)` | Circular motion |
| `get_ee_position()` | Get current EE position |
| `get_joint_positions()` | Get current joint angles |
| `add_marker(name, position, color)` | Add visualization marker |
| `remove_marker(name)` | Remove marker |
| `clear_markers()` | Remove all markers |

### Gripper

| Method | Description |
|--------|-------------|
| `gripper.open()` | Open gripper |
| `gripper.close()` | Close gripper |
| `gripper.set(position)` | Set position (0=closed, 1=open) |
| `gripper.get()` | Get current position |

### HiwonderXArm

| Method | Description |
|--------|-------------|
| `connect()` | Connect to robot |
| `disconnect()` | Disconnect |
| `get_battery_voltage()` | Read battery voltage |
| `servo_off()` | Disable servos (manual mode) |

## Servo Mapping (Hiwonder xArm1S)

| Servo ID | Joint |
|----------|-------|
| 1 | Base rotation |
| 2 | Shoulder |
| 3 | Elbow |
| 4 | Wrist pitch |
| 5 | Wrist rotation |
| 6 | Gripper |

## Custom Hardware Interface

```python
from xarm_controller.hardware.base import HardwareInterface
import numpy as np

class MyHardware(HardwareInterface):
    def connect(self) -> bool:
        return True
    
    def disconnect(self) -> None:
        pass
    
    def is_connected(self) -> bool:
        return True
    
    def get_joint_positions(self) -> np.ndarray:
        return np.zeros(5)
    
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        return True
    
    def get_gripper_position(self) -> float:
        return 1.0
    
    def set_gripper_position(self, position: float) -> bool:
        return True
    
    @property
    def n_joints(self) -> int:
        return 5
```

## Package Structure

```
xarm_controller/
├── xarm_controller/
│   ├── __init__.py           # Main exports
│   ├── core/
│   │   ├── robot_model.py    # Pinocchio model
│   │   ├── ik_solver.py      # IK solver
│   │   └── trajectory.py     # Trajectory generation
│   ├── hardware/
│   │   ├── base.py           # Abstract interface
│   │   ├── sim.py            # Simulated hardware
│   │   ├── hiwonder.py       # Hiwonder xArm driver
│   │   └── utils.py          # Connection utilities
│   ├── control/
│   │   ├── arm_controller.py # Main controller
│   │   └── gripper.py        # Gripper control
│   └── viz/
│       └── visualizer.py     # MeshCat visualization
├── urdf/
│   ├── xarm.urdf
│   └── meshes/               # 3D files of the arm
├── examples/
├── setup.py
├── pyproject.toml
└── README.md
```

## Troubleshooting

### "No module named 'pin'"
```bash
# Install pinocchio
conda install -c conda-forge pinocchio
# OR
pip install pin
```

### "Permission denied" on serial port (Linux)
```bash
sudo usermod -a -G dialout $USER
# Log out and back in
```

### USB device not found
```bash
# Check if device is connected
lsusb | grep -i arm

# For WSL, use usbipd to attach USB device
```

### Visualization not opening
```bash
pip install meshcat
# Open the printed URL manually in browser
```

## License

MIT

The 3D files in `urdf/meshes` come from [nuro-arm](https://github.com/dmklee/nuro-arm) by David M. Klee, also under the MIT License. See [urdf/meshes](urdf/meshes/README.md).
