"""
Animation Utilities
Helper functions for trajectory interpolation and animation.
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from .vis import render_robot_frame, setup_3d_axis
from .robot import robot


def interpolate_trajectory(keyframes: np.ndarray, max_delta: float = 0.01) -> np.ndarray:
    """
    Interpolate between keyframes with constant velocity constraint.
    
    Args:
        keyframes: (K, N, 2) array of K keyframes, each with N segments and 2 angles
        max_delta: Maximum change in any joint angle per frame (radians)
        
    Returns:
        trajectory: (M, N, 2) interpolated trajectory with M frames
    """
    if keyframes.shape[0] < 2:
        return keyframes
    
    trajectory = [keyframes[0]]
    
    for i in range(len(keyframes) - 1):
        start = keyframes[i]
        end = keyframes[i + 1]
        
        # Calculate maximum difference across all joints
        diff = end - start
        max_diff = np.max(np.abs(diff))
        
        # Calculate number of steps needed
        if max_diff > 0:
            num_steps = int(np.ceil(max_diff / max_delta))
            
            # Generate interpolated frames
            for step in range(1, num_steps + 1):
                alpha = step / num_steps
                interpolated = start + alpha * diff
                trajectory.append(interpolated)
    
    return np.array(trajectory)


def create_animation(trajectory: np.ndarray, fps: int = 30, title: str = "MuxArm Animation"):
    """
    Create matplotlib animation from trajectory.
    
    Args:
        trajectory: (M, N, 2) array of M frames
        fps: Frames per second
        title: Animation title
        
    Returns:
        Animation object
    """
    # Setup figure
    plt.rcParams.update({
        'font.family': 'Times New Roman',
        'axes.titlesize': 14,
        'axes.labelsize': 12,
    })
    
    fig = plt.figure(figsize=(8, 8), dpi=100)
    ax = fig.add_subplot(111, projection='3d')
    
    def update(frame_idx):
        """Update animation frame."""
        ax.clear()
        setup_3d_axis(ax, title=title)
        
        joint_angles = trajectory[frame_idx]
        current_time = frame_idx / fps
        
        # Render robot
        render_robot_frame(ax, joint_angles, lengths=robot.l, n_points=50)
        
        # Update text
        ax.text2D(0.02, 0.95, f'Time: {current_time:.2f}s', 
                 transform=ax.transAxes, fontsize=12)
        ax.text2D(0.02, 0.90, f'Frame: {frame_idx + 1}/{len(trajectory)}', 
                 transform=ax.transAxes, fontsize=10)
    
    # Create animation
    anim = FuncAnimation(
        fig, update,
        frames=len(trajectory),
        interval=1000/fps,
        repeat=True
    )
    
    return anim, fig
