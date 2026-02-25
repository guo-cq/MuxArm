"""
MuxArm Kinematics
Simple interface for kinematics computation.
"""
import numpy as np
from control.kinematics_utils import (
    forward_kinematics,
    inverse_kinematics,
    joint_to_cable,
    cable_to_joint,
    verify_kinematics,
    generate_random_configuration
)


if __name__ == "__main__":
    # Example usage
    print("MuxArm Kinematics")
    print("=" * 60)
    
    # Define a test configuration
    joint_angles = np.array([[0.2, 0],
                             [0.3, 0.4],
                             [0.4, 0.8]]) * np.pi
    
    print("\nTest joint angles (radians):")
    print(joint_angles)
    
    # Verify kinematics
    print("\nVerifying kinematics...")
    results = verify_kinematics(joint_angles, verbose=True)
    
    print("\n" + "=" * 60)
    print("Kinematics verification complete!")
    print("\nFor visualization, run: python animation.py")
