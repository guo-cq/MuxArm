"""
MuxArm Animation
Simple interface for 3D visualization and keyframe animation.
"""
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

from control.vis import visualize_fk
from control.animation_utils import interpolate_trajectory, create_animation


def visualize_static(joint_angles: np.ndarray, title: str = "MuxArm"):
    """
    Visualize a single robot configuration in 3D.
    
    Args:
        joint_angles: (N, 2) array where each row is [theta, phi] in radians
        title: Plot title
    """
    visualize_fk(joint_angles, elev=30, azim=45)


def animate_keyframes(keyframes: np.ndarray,
                     max_delta: float = 0.01,
                     fps: int = 30,
                     title: str = "MuxArm Animation"):
    """
    Animate robot motion through keyframes with smooth interpolation.
    
    Args:
        keyframes: (K, N, 2) array of K keyframes (joint angles in radians)
        max_delta: Maximum joint angle change per frame (radians)
        fps: Frames per second for animation
        title: Animation title
    """
    # Interpolate trajectory
    print(f"Interpolating trajectory with max_delta={max_delta} rad/frame...")
    trajectory = interpolate_trajectory(keyframes, max_delta)
    duration = len(trajectory) / fps
    print(f"Generated {len(trajectory)} frames for {duration:.2f} seconds at {fps} fps")
    
    # Create and show animation
    print("Starting animation...")
    anim, fig = create_animation(trajectory, fps=fps, title=title)
    plt.show()
    
    return anim


# ============================================================================
# Demo Functions
# ============================================================================

def demo_static():
    """Demo: Visualize a single configuration."""
    print("\n" + "="*60)
    print("Demo 1: Static Configuration Visualization")
    print("="*60)
    
    joint_angles = np.array([[0.2, 0],
                             [0.3, 0.4],
                             [0.4, 0.8]]) * np.pi
    
    print("\nJoint angles (radians):")
    print(joint_angles)
    print("\nDisplaying 3D visualization...")
    
    visualize_static(joint_angles, title="MuxArm - Static Configuration")


def demo_animation():
    """Demo: Animate through keyframes."""
    print("\n" + "="*60)
    print("Demo 2: Keyframe Animation")
    print("="*60)
    
    # Define keyframes
    keyframes = np.array([
        [[0, 0], [0, 0], [0, 0]],                                    # Home
        [[0.3, 0], [0.3, 0], [0.3, 0]],                             # Bend forward
        [[0.3, np.pi/2], [0.3, np.pi/2], [0.3, np.pi/2]],          # Bend sideways
        [[0.2, 0], [0.3, 0.4], [0.4, 0.8]],                        # Complex pose
        [[0, 0], [0, 0], [0, 0]],                                    # Return home
    ]) * np.pi
    
    print(f"\nAnimating through {len(keyframes)} keyframes")
    print("Settings: max_delta=0.01 rad/frame, fps=30")
    
    animate_keyframes(keyframes, max_delta=0.01, fps=30, title="MuxArm Animation")


def demo_circular_motion():
    """Demo: Smooth circular motion."""
    print("\n" + "="*60)
    print("Demo 3: Circular Motion")
    print("="*60)
    
    # Generate circular motion keyframes
    num_keyframes = 8
    angles = np.linspace(0, 2*np.pi, num_keyframes + 1)[:-1]
    
    keyframes = []
    for angle in angles:
        joint_angles = np.array([
            [0.3, angle],
            [0.2, angle],
            [0.1, angle]
        ])
        keyframes.append(joint_angles)
    
    # Close the loop
    keyframes.append(keyframes[0])
    keyframes = np.array(keyframes)
    
    print(f"\nGenerating circular motion with {len(keyframes)} keyframes")
    
    animate_keyframes(keyframes, max_delta=0.01, fps=30, title="MuxArm - Circular Motion")


if __name__ == "__main__":
    print("MuxArm Animation Module")
    print("="*60)
    print("\nAvailable demos:")
    print("1. Static configuration visualization")
    print("2. Keyframe animation")
    print("3. Circular motion")
    print("\nRunning demos...")
    
    # Run demo 1
    # demo_static()
    
    # Run demo 2
    demo_animation()
    
    # run demo 3
    # demo_circular_motion()
    
    print("\n" + "="*60)
    print("Demos complete!")
