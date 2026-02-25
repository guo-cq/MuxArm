# MuxArm

A three-segment cable-driven continuum robot with kinematics computation and 3D visualization.

## Quick Start

```bash
# Install dependencies
pip install numpy matplotlib

# Run kinematics verification
python kinematics.py

# Run animation demo
python animation.py
```

### Basic Usage

```python
import numpy as np
from control.kinematics_utils import forward_kinematics, inverse_kinematics, verify_kinematics
from control.vis import visualize_fk

# Define joint angles [theta, phi] for each segment
joint_angles = np.array([[0.2, 0], [0.3, 0.4], [0.4, 0.8]]) * np.pi

# Forward kinematics
pose = forward_kinematics(joint_angles)

# Inverse kinematics
target_pose = pose
solution = inverse_kinematics(target_pose, initial_guess=joint_angles)

# Visualize
visualize_fk(joint_angles)
```

## Features

- **Forward/Inverse Kinematics**: Compute end-effector pose and joint angles
- **Cable-Space Transformations**: Map between joint angles and cable lengths
- **3D Visualization**: High-quality rendering with segment geometry
- **Animation**: Keyframe interpolation with constant velocity control

## Technical Details

### Robot Configuration
- 3 segments: [150, 150, 120] mm
- Cable routing radius: 26.5 mm
- Joint limits: θ ∈ [0°, 70°], φ ∈ [0°, 360°]

### Kinematics Model
Each segment uses constant curvature parameterization with bending angle θ and orientation φ. The cable-driven actuation maps joint space to cable length changes through geometric relationships.

### Inverse Kinematics
Parallel sampling with gradient descent. Generates multiple random initializations and selects the solution closest to the initial guess. Typical solve time: ~0.1s for 100 samples.

### Project Structure
```
├── animation.py              # Animation interface
├── kinematics.py             # Kinematics interface
├── control/
│   ├── kinematics_utils.py   # Core kinematics
│   ├── cable.py              # Cable transformations
│   ├── task_gpu.py           # FK/IK implementation
│   ├── vis.py                # Visualization
│   ├── robot.py              # Robot parameters
│   └── ...
└── MATLAB_kinematics/        # MATLAB reference
```
