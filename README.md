# xArm Control Package

Easy-to-use IK control for xArm with simulation and hardware support.

## Installation

```bash
cd ~/ros2_ws/src/xarm_control
pip install -e .
```

## Quick Start

```python
from xarm_control import ArmController

# Simulation mode (with visualization)
arm = ArmController(mode='sim')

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
from xarm_control import ArmController
from xarm_control.hardware.hiwonder import HiwonderXArm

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

arm.move_to(0.15, 0, 0.1)
arm.gripper.close()
```

## Checking if Arm is Connected

```python
from xarm_control.hardware import (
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
python -m xarm_control.hardware.utils
```

### Hiwonder xArm1S Servo Mapping

| Servo ID | Joint |
|----------|-------|
| 1 | Base rotation |
| 2 | Shoulder |
| 3 | Elbow |
| 4 | Wrist pitch |
| 5 | Wrist rotation |
| 6 | Gripper |

## Implementing Hardware Interface

Create your own hardware driver by implementing `HardwareInterface`:

```python
from xarm_control.hardware.base import HardwareInterface
import numpy as np

class MyHardware(HardwareInterface):
    def connect(self) -> bool:
        # Connect to your robot
        return True
    
    def disconnect(self) -> None:
        pass
    
    def is_connected(self) -> bool:
        return True
    
    def get_joint_positions(self) -> np.ndarray:
        # Read from hardware
        return np.zeros(5)
    
    def set_joint_positions(self, positions: np.ndarray, speed: float = 1.0) -> bool:
        # Send to hardware
        return True
    
    def get_gripper_position(self) -> float:
        return 1.0
    
    def set_gripper_position(self, position: float) -> bool:
        return True
    
    @property
    def n_joints(self) -> int:
        return 5
```

## Trajectory Generation

```python
from xarm_control import ArmController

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

## API Reference

### ArmController

| Method | Description |
|--------|-------------|
| `move_to(x, y, z)` | Move EE to position using IK |
| `move_relative(dx, dy, dz)` | Move relative to current position |
| `move_joints(positions)` | Direct joint control |
| `home()` | Move to home position |
| `follow_trajectory(waypoints)` | Follow Cartesian waypoints |
| `follow_linear(end_pos)` | Straight line motion |
| `follow_circular(center, radius)` | Circular motion |
| `get_ee_position()` | Get current EE position |
| `get_joint_positions()` | Get current joint angles |

### Gripper

| Method | Description |
|--------|-------------|
| `gripper.open()` | Open gripper |
| `gripper.close()` | Close gripper |
| `gripper.set(position)` | Set position (0-1) |
| `gripper.get()` | Get current position |

## Examples

```bash
# Simple move demo
python examples/simple_move.py

# Trajectory demo
python examples/trajectory_demo.py

# Hardware template
python examples/hardware_template.py
```

## Package Structure

```
xarm_control/
├── xarm_control/
│   ├── core/
│   │   ├── robot_model.py    # Pinocchio model
│   │   ├── ik_solver.py      # IK solver
│   │   └── trajectory.py     # Trajectory generation
│   ├── hardware/
│   │   ├── base.py           # Abstract interface
│   │   └── sim.py            # Simulated hardware
│   ├── control/
│   │   ├── arm_controller.py # Main controller
│   │   └── gripper.py        # Gripper control
│   └── viz/
│       └── visualizer.py     # MeshCat visualization
├── urdf/
│   └── xarm.urdf
├── examples/
└── README.md
```
