"""
Robot Configuration Parameters
Defines the physical parameters and constraints of the MuxArm continuum robot.
"""
import numpy as np
from dataclasses import dataclass, field

@dataclass
class Robot:
    """
    Robot configuration parameters for MuxArm continuum manipulator.
    
    Attributes:
        N: Number of segments (default: 3)
        l: Segment lengths in meters [seg1, seg2, seg3]
        total_L: Total robot length in meters
        k: Curvature discretization parameter
        ra1: Cable routing radius in meters
        m1: Number of cables per segment
        beta: Angular spacing between cables (radians)
        org: Base orientation offset (radians)
        alpha: Segment base anchor angles (computed in __post_init__)
        thelim: Bending angle limits [min, max] in radians
        philim: Orientation angle limits [min, max] in radians
    """
    N: int = 3
    l: np.ndarray = field(default_factory=lambda: np.array([150, 150, 120], dtype=float) * 1e-3)
    total_L: float = 420e-3
    k: int = 20

    ra1: float = 0.0265
    m1: int = 3
    beta: float = 2 * np.pi / 3
    org: float = 0

    alpha: np.ndarray = field(init=False)

    thelim: np.ndarray = field(default_factory=lambda: np.array([0, np.deg2rad(70)]))
    philim: np.ndarray = field(default_factory=lambda: np.array([0, np.deg2rad(360)]))

    def __post_init__(self):
        """Compute segment base anchor angles from base orientation."""
        self.alpha = np.deg2rad(np.array([self.org, self.org + 33, self.org - 44]))

robot = Robot()
