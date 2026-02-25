"""
Kinematics Utilities
Core kinematics computation functions for MuxArm.
"""
import numpy as np
import time
from .robot import robot
from .task_gpu import fk_joint_to_task, iku_task2joint, generate_random_angles
from .cable import joint2cable, cable2joint


def forward_kinematics(joint_angles: np.ndarray) -> np.ndarray:
    """
    Compute forward kinematics from joint angles to end-effector pose.
    
    Args:
        joint_angles: (N, 2) array where each row is [theta, phi] for each segment
        
    Returns:
        T: (4, 4) homogeneous transformation matrix of end-effector pose
    """
    return fk_joint_to_task(joint_angles)


def inverse_kinematics(target_pose: np.ndarray, 
                       initial_guess: np.ndarray = None,
                       num_samples: int = 100,
                       batch_size: int = 128) -> np.ndarray:
    """
    Compute inverse kinematics from target pose to joint angles.
    Uses parallel sampling for robust solution finding.
    
    Args:
        target_pose: (4, 4) target homogeneous transformation matrix
        initial_guess: (N, 2) initial joint angle guess. If None, uses zero configuration
        num_samples: Number of IK solutions to sample
        batch_size: Batch size for parallel computation
        
    Returns:
        joint_angles: (N, 2) array of joint angles [theta, phi]
    """
    if initial_guess is None:
        initial_guess = np.zeros((robot.N, 2))
    
    # No obstacles for now
    cube_info = {"exist": False}
    cylinder_info = {"exist": False}
    sphere_info = {"exist": False}
    
    return iku_task2joint(
        initial_guess, target_pose, 
        cube_info, cylinder_info, sphere_info,
        choice=1, num_samples=num_samples, batch_size=batch_size
    )


def joint_to_cable(joint_angles: np.ndarray) -> np.ndarray:
    """
    Transform joint angles to cable length changes.
    
    Args:
        joint_angles: (N, 2) array where each row is [theta, phi]
        
    Returns:
        cable_lengths: (N, 3) array of cable length changes for each segment
    """
    return joint2cable(joint_angles, robot.l)


def cable_to_joint(cable_lengths: np.ndarray) -> np.ndarray:
    """
    Transform cable length changes to joint angles.
    
    Args:
        cable_lengths: (N, 3) array of cable length changes
        
    Returns:
        joint_angles: (N, 2) array where each row is [theta, phi]
    """
    return cable2joint(cable_lengths)


def verify_kinematics(joint_angles: np.ndarray, verbose: bool = True) -> dict:
    """
    Verify forward and inverse kinematics consistency.
    
    Args:
        joint_angles: (N, 2) array of joint angles to verify
        verbose: If True, print detailed results
        
    Returns:
        dict with verification results including errors and timing
    """
    results = {}
    
    # Forward kinematics
    T_target = forward_kinematics(joint_angles)
    results['target_pose'] = T_target
    
    # Inverse kinematics
    if verbose:
        print('Computing inverse kinematics...')
    start_time = time.time()
    q_solve = inverse_kinematics(T_target, initial_guess=joint_angles)
    ik_time = time.time() - start_time
    results['ik_time'] = ik_time
    results['ik_solution'] = q_solve
    
    # Verify IK solution
    T_solve = forward_kinematics(q_solve)
    ik_error = T_solve - T_target
    results['ik_error'] = ik_error
    results['ik_error_norm'] = np.linalg.norm(ik_error)
    
    # Cable space transformation
    cable_lengths = joint_to_cable(joint_angles)
    results['cable_lengths'] = cable_lengths
    
    joint_recovered = cable_to_joint(cable_lengths)
    T_recovered = forward_kinematics(joint_recovered)
    cable_error = T_recovered - T_target
    results['cable_error'] = cable_error
    results['cable_error_norm'] = np.linalg.norm(cable_error)
    
    if verbose:
        print(f"\nKinematics Verification Results:")
        print(f"IK computation time: {ik_time:.6f} seconds")
        print(f"IK error norm: {results['ik_error_norm']:.6e}")
        print(f"Cable transformation error norm: {results['cable_error_norm']:.6e}")
        print(f"\nCable length changes (mm):")
        print(cable_lengths * 1000)
    
    return results


def generate_random_configuration() -> np.ndarray:
    """
    Generate random valid joint angles within robot limits.
    
    Returns:
        joint_angles: (N, 2) array of random joint angles
    """
    return generate_random_angles()
