"""
Cable-Driven Kinematics for MuxArm
Transforms between joint space (theta, phi) and cable space (length changes).
Implements constant curvature model for tendon-driven continuum robot.
"""
import numpy as np
from .robot import robot

_EPS = 1e-6


def single_joint2cable(the: float, phi: float, l: float, i: int, j: int) -> float:
    """
    Calculate cable length change for segment i, cable j under bending (the, phi).
    
    Args:
        the: Bending angle (radians)
        phi: Bending plane orientation (radians)
        l: Segment length (meters)
        i: Segment index (1-based)
        j: Cable index within segment (1-based)
        
    Returns:
        Cable length change (meters)
    """
    ra = robot.ra1
    # Cable anchor angle: base angle (alpha_i) + group offset
    psi = robot.alpha[i - 1] + 2 * np.pi * (j - 1) / 3
    # If bending angle is negligible, return 0 (analytical limit)
    if abs(the) < _EPS:
        return 0.0
    # Cable length change using constant curvature model
    return 2 * robot.k * np.sin(the / (2 * robot.k)) * (l / the - ra * np.cos(psi - phi)) - l

def joint2cable(joint_angle: np.ndarray, l: np.ndarray) -> np.ndarray:
    """
    Map joint space angles (theta_i, phi_i) to cable length changes.
    
    Args:
        joint_angle: (N,2) array where each row is [theta, phi] for a segment
        l: (N,) array of segment lengths
        
    Returns:
        dl: (N,3) array where each row contains length changes for 3 cables in that segment
    """
    N = robot.N
    dl = np.zeros((N, 3))
    # Calculate cable length changes for each segment
    for j in range(3):  # Cable j
        for i in range(N):  # Segment i
            # Accumulate effect of all segments up to and including segment i on cable j
            for n in range(i + 1):
                the_n = joint_angle[n, 0]
                phi_n = joint_angle[n, 1]
                dl[i, j] += single_joint2cable(the_n, phi_n, l[n], i + 1, j + 1)
    return dl


def single_cable2joint(dy1: float, dy2: float, dy3: float, l: float) -> tuple:
    """
    Calculate local bending angle theta and local orientation tilde_phi from cable length changes.
    
    Args:
        dy1, dy2, dy3: Length changes of three cables in a segment
        l: Segment length
        
    Returns:
        (theta, tilde_phi): Local bending angle and orientation
    """
    # Calculate local bending plane orientation
    phi_local = np.arctan2(-np.sqrt(3) * (dy2 - dy3), (dy2 + dy3 - 2 * dy1))
    # Adjust atan2 output to [0, 2π)
    if phi_local < 0 and dy2 < dy3:
        phi_local += np.pi
    elif phi_local > 0 and dy2 > dy3:
        phi_local += np.pi
    elif phi_local < 0 and dy2 > dy3:
        phi_local += 2 * np.pi
    # Calculate bending angle
    theta = (np.sqrt(3 * (dy2 - dy3) ** 2
             + 3 * (dy2 + dy3 - 2 * dy1) ** 2) * l
             / (robot.ra1 * np.sqrt(1 + 2 * np.cos(phi_local) ** 2)
             * (3 * l + (dy1 + dy2 + dy3))))
    return theta, phi_local


def cable2joint(dl: np.ndarray) -> np.ndarray:
    """
    Inverse map from cable length changes to joint angles.
    
    Args:
        dl: (N,3) array of cable length changes
        
    Returns:
        joint_angle: (N,2) array where each row is [theta, phi]
    """
    N = robot.N
    dy = dl.copy()
    joint_angle = np.zeros((N, 2))
    the = np.zeros(N)
    phi = np.zeros(N)
    # Calculate joint angles segment by segment from base to tip
    for i in range(N):
        if i == 0:
            # First segment: solve directly from cable changes
            the[i], phi_local = single_cable2joint(dy[i, 0], dy[i, 1], dy[i, 2], robot.l[i])
            # Add segment base anchor angle offset to get global phi
            phi[i] = phi_local + robot.alpha[i]
            if phi[i] >= 2 * np.pi:
                phi[i] -= 2 * np.pi
        else:
            # Distal segments: subtract effects of previous segments
            for n in range(i):
                for j in range(3):
                    dlc = single_joint2cable(the[n], phi[n], robot.l[n], i + 1, j + 1)
                    dy[i, j] -= dlc
            # Calculate local angles from net cable changes
            the[i], phi_local = single_cable2joint(dy[i, 0], dy[i, 1], dy[i, 2], robot.l[i])
            # Convert to global phi
            phi[i] = (phi_local + robot.alpha[i]) % (2 * np.pi)

        joint_angle[i, 0] = the[i]
        joint_angle[i, 1] = phi[i]
    return joint_angle
