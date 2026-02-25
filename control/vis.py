"""
3D Visualization for MuxArm Continuum Robot
Provides forward kinematics visualization and trajectory animation.
"""
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
import numpy as np
import matplotlib

matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

from matplotlib.ticker import MaxNLocator
import cv2
from control.task_gpu import trans_joint_to_task
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


def visualize_fk(joint_angles: np.ndarray,
                 lengths: np.ndarray = None,
                 n_points: int = 100,
                 elev: float = 30,
                 azim: float = 45):
    """
    3D visualization of continuum robot with circular arc interpolation.
    
    Args:
        joint_angles: (N,2) array where each row is [theta, phi] for each segment
        lengths: (N,) array of segment lengths in meters; defaults to [0.151, 0.151, 0.118]
        n_points: Number of interpolation points per segment
        elev: Elevation angle for 3D view
        azim: Azimuth angle for 3D view
    """
    plt.rcParams.update({
        'font.family': 'Times New Roman',
        'axes.titlesize': 14,
        'axes.labelsize': 12,
        'xtick.labelsize': 12,
        'ytick.labelsize': 12,
    })

    if lengths is None:
        lengths = np.array([151, 151, 118], dtype=float) * 1e-3

    # Calculate base transformation for each segment
    T_bases = [np.eye(4)]
    for (θ, φ), L in zip(joint_angles, lengths):
        T_bases.append(T_bases[-1] @ trans_joint_to_task(θ, φ, L))

    all_seg_pts = []
    fig = plt.figure(figsize=(5, 5), dpi=300)
    ax = fig.add_subplot(111, projection='3d')
    ax.set_box_aspect([1, 1, 1])

    colors = [
        (41 / 255, 127 / 255, 203 / 255),  # Segment 1: Blue
        (230 / 255, 159 / 255, 0 / 255),   # Segment 2: Orange
        (0 / 255, 158 / 255, 115 / 255)    # Segment 3: Green
    ]

    # Draw each segment curve
    for i, ((θ, φ), L) in enumerate(zip(joint_angles, lengths)):
        s_list = np.linspace(0, L, n_points)
        seg_pts = []
        for s in s_list:
            θ_s = θ / L * s
            P = T_bases[i] @ trans_joint_to_task(θ_s, φ, s)
            seg_pts.append(P[:3, 3])
        seg_pts = np.vstack(seg_pts)
        all_seg_pts.append(seg_pts)
        ax.plot(seg_pts[:, 0], seg_pts[:, 1], seg_pts[:, 2],
                lw=5, color=colors[i], label=f'segment {i + 1}')

    # Mark end effector
    end = T_bases[-1][:3, 3]
    ax.scatter(*end, s=70, c='r', marker='*', label='End')
    
    # Draw end effector disk
    R = 0.03
    h2 = 0.004
    theta = np.linspace(0, 2 * np.pi, 30)
    last_seg = all_seg_pts[-1]
    t = last_seg[-1] - last_seg[-2]
    t /= np.linalg.norm(t)
    
    ref = np.array([0, 0, 1])
    if abs(np.dot(t, ref)) > 0.9:
        ref = np.array([0, 1, 0])
    u = np.cross(t, ref)
    u /= np.linalg.norm(u)
    v = np.cross(t, u)
    
    top = np.array([end + t * h2 + R * (np.cos(th) * u + np.sin(th) * v) for th in theta])
    bot = np.array([end - t * h2 + R * (np.cos(th) * u + np.sin(th) * v) for th in theta])
    
    faces = [top.tolist(), bot[::-1].tolist()]
    for k in range(len(theta) - 1):
        faces.append([
            top[k].tolist(), top[k + 1].tolist(),
            bot[k + 1].tolist(), bot[k].tolist()])
    faces.append([
        top[-1].tolist(), top[0].tolist(),
        bot[0].tolist(), bot[-1].tolist()])
    
    end_disk = Poly3DCollection(
        faces,
        facecolors=(colors[-1][0], colors[-1][1], colors[-1][2], 0.3),
        edgecolors='k',
        linewidths=0.2
    )
    ax.add_collection3d(end_disk)

    # Draw cross-section disks along backbone every 20mm
    pts = np.vstack(all_seg_pts)
    dists = np.linalg.norm(pts[1:] - pts[:-1], axis=1)
    s_total = np.concatenate([[0], np.cumsum(dists)])
    steps = np.arange(0, s_total[-1], 0.02)  # Every 20mm
    R = 0.03
    h2 = 0.004
    theta = np.linspace(0, 2 * np.pi, 30)
    seg_bounds = np.concatenate([[0], np.cumsum(lengths)])

    for ds in steps:
        idx = np.searchsorted(s_total, ds)
        c = pts[idx]
        ax.scatter(c[0], c[1], c[2], c='k', s=10)
        
        if idx < len(pts) - 1:
            t = pts[idx + 1] - pts[idx]
        else:
            t = pts[idx] - pts[idx - 1]
        t /= np.linalg.norm(t)
        
        ref = np.array([0, 0, 1])
        if abs(np.dot(t, ref)) > 0.9:
            ref = np.array([0, 1, 0])
        u = np.cross(t, ref)
        u /= np.linalg.norm(u)
        v = np.cross(t, u)
        
        top = np.array([c + t * h2 + R * (np.cos(th) * u + np.sin(th) * v) for th in theta])
        bot = np.array([c - t * h2 + R * (np.cos(th) * u + np.sin(th) * v) for th in theta])
        
        seg_idx = np.searchsorted(seg_bounds, ds, side='right') - 1
        facecol = (*colors[seg_idx], 0.2)

        faces = [top.tolist(), bot[::-1].tolist()]
        for k in range(len(theta) - 1):
            faces.append([
                top[k].tolist(), top[k + 1].tolist(),
                bot[k + 1].tolist(), bot[k].tolist()
            ])
        faces.append([
            top[-1].tolist(), top[0].tolist(),
            bot[0].tolist(), bot[-1].tolist()
        ])

        poly = Poly3DCollection(
            faces,
            facecolors=facecol,
            edgecolors='k',
            linewidths=0.2
        )
        ax.add_collection3d(poly)

    # Set axes and view
    ax.set_xlim(-0.25, 0.25)
    ax.set_ylim(-0.25, 0.25)
    ax.set_zlim(0, 0.5)
    ax.zaxis.set_major_locator(MaxNLocator(nbins=4))
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title('MuxArm')
    ax.view_init(elev=elev, azim=azim)
    plt.show()


def render_fk_frame(joint_angles: np.ndarray,
                    lengths: np.ndarray,
                    n_points: int = 60,
                    elev: float = 30,
                    azim: float = 45,
                    dpi: int = 110) -> np.ndarray:
    """
    Render a single frame of the robot configuration for animation.
    
    Returns:
        RGB image array
    """
    if lengths is None:
        lengths = np.array([0.150, 0.150, 0.118], dtype=float)

    T_bases = [np.eye(4)]
    for (theta, phi), L in zip(joint_angles, lengths):
        T_bases.append(T_bases[-1] @ trans_joint_to_task(theta, phi, L))

    fig = plt.figure(figsize=(5, 5), dpi=dpi)
    ax = fig.add_subplot(111, projection='3d')

    # Draw coordinate axes
    axis_len = 0.6
    ax.quiver(0, 0, 0, axis_len, 0, 0, color='r', arrow_length_ratio=0.08)
    ax.quiver(0, 0, 0, 0, axis_len, 0, color='g', arrow_length_ratio=0.08)
    ax.quiver(0, 0, 0, 0, 0, axis_len, color='b', arrow_length_ratio=0.08)
    ax.text(axis_len, 0, 0, 'X', color='r')
    ax.text(0, axis_len, 0, 'Y', color='g')
    ax.text(0, 0, axis_len, 'Z', color='b')

    colors = plt.cm.tab10.colors
    for i, ((theta, phi), L) in enumerate(zip(joint_angles, lengths)):
        s_vals = np.linspace(0, L, n_points)
        pts = []
        for s in s_vals:
            theta_s = theta / L * s
            T_seg = trans_joint_to_task(theta_s, phi, s)
            P = T_bases[i] @ T_seg
            pts.append(P[:3, 3])
        pts = np.vstack(pts)
        ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], lw=2.5, color=colors[i % len(colors)])

    ax.set_xlim(-0.2, 0.2)
    ax.set_ylim(-0.2, 0.2)
    ax.set_zlim(0, 0.4)
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.view_init(elev=elev, azim=azim)
    plt.tight_layout(pad=0.2)

    fig.canvas.draw()
    w, h = fig.canvas.get_width_height()
    rgb = np.frombuffer(fig.canvas.tostring_rgb(), dtype=np.uint8).reshape(h, w, 3)
    plt.close(fig)
    return rgb


def animate_trajectory(traj_joint, lengths, dt=0.01, window_name="Continuum Arm 3D"):
    """
    Animate a trajectory using OpenCV.
    
    Args:
        traj_joint: List of joint angle configurations
        lengths: Segment lengths
        dt: Time step between frames
        window_name: OpenCV window name
    """
    cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)
    for q in traj_joint:
        frame = render_fk_frame(q, lengths)
        cv2.imshow(window_name, frame[:, :, ::-1])  # RGB to BGR
        if cv2.waitKey(int(dt * 1000)) & 0xFF == 27:  # ESC to quit
            break
    cv2.destroyAllWindows()


# Segment visualization styles
seg_styles = {
    0: {  # Segment 1: Blue
        "cable_colors": ["#6FB4F0", "#297FCB", "#184B8F"],
        "theta_color": "#297FCB",
        "theta_marker": "o"
    },
    1: {  # Segment 2: Orange
        "cable_colors": ["#F6C37E", "#E69F00", "#8A5C00"],
        "theta_color": "#E69F00",
        "theta_marker": "s"
    },
    2: {  # Segment 3: Green
        "cable_colors": ["#9FDDBB", "#009E73", "#004F32"],
        "theta_color": "#009E73",
        "theta_marker": "^"
    }
}
line_styles = ["-", "--", ":"]  # Line styles for three cables


def show_evaluation_plots(traj_flat, traj_joint, name, t_axis=None):
    """
    Trajectory evaluation plots with cable lengths and bending angles.
    
    Args:
        traj_flat: Cable length trajectory data (N, 9)
        traj_joint: Joint angle trajectory data (N, 3, 2)
        name: Plot title
        t_axis: Time axis array. If None, uses frame indices.
    """
    # Prepare data
    data_cable = np.vstack(traj_flat)  # (N, 9)
    data_theta = np.vstack([j[:, 0] for j in traj_joint])  # (N, 3)

    # Use frame indices if no time axis provided
    if t_axis is None:
        t_axis = np.arange(len(data_cable))
    else:
        t_axis = np.asarray(t_axis, dtype=float)
        assert len(t_axis) == len(data_cable), \
            "t_axis length must match trajectory frame count"

    # Configure plot style
    plt.rcParams.update({
        'font.family': 'Times New Roman',
        'axes.titlesize': 12,
        'axes.labelsize': 10,
        'xtick.labelsize': 8,
        'ytick.labelsize': 8,
    })

    fig, axes = plt.subplots(
        4, 1,
        figsize=(4, 3.2),
        dpi=300,
        sharex=True,
        gridspec_kw={
            'height_ratios': [1, 1, 1, 2],
            'hspace': 0.05,
        }
    )

    y_lim_vals = [30, 60, 80]

    # Plot cable lengths for each segment
    for seg in range(3):
        cols = range(seg * 3, seg * 3 + 3)
        ax = axes[seg]
        for i, col in enumerate(cols):
            ax.plot(t_axis, data_cable[:, col] * 1000,
                    color=seg_styles[seg]["cable_colors"][i],
                    linestyle=line_styles[i],
                    linewidth=1.2)
            ax.grid(axis='y', alpha=0.3)

            lim = y_lim_vals[seg]
            ax.set_ylim(-lim, lim)
            ticks = [-lim, 0, lim]
            ax.set_yticks(ticks)
            ax.set_yticklabels([f"{t:.0f}" for t in ticks], fontsize=8)

        ax.tick_params(axis='x', which='both',
                       bottom=False, top=False,
                       labelbottom=False)
        ax.tick_params(
            axis='y',
            which='both',
            labelleft=False
        )

    # Plot bending angles
    ax4 = axes[3]
    for seg in range(3):
        ax4.plot(t_axis,
                 data_theta[:, seg],
                 color=seg_styles[seg]["theta_color"],
                 linewidth=1.2,
                 marker=seg_styles[seg]["theta_marker"],
                 markersize=3,
                 label=f"Seg{seg + 1}")

    # Add vertical line at end time
    T_end = float(t_axis[-1])
    ax4.axvline(T_end, color='k', linestyle='--', linewidth=0.8)
    ymin, ymax = ax4.get_ylim()
    ax4.text(
        T_end - 27,
        ymax * 0.2,
        f"{T_end:.1f} s",
        ha='left',
        va='top',
        fontsize=8
    )

    ax4.set_ylim(-0.1, 2)
    ax4.set_xlim(-5, 232)
    xticks = [0, 50, 100, 150, 200]
    ax4.set_xticks(xticks)
    ax4.set_yticks([0, 1, 2])
    ax4.grid(axis='y', alpha=0.3)

    # Adjust bottom subplot position
    pos4 = axes[3].get_position()
    axes[3].set_position([
        pos4.x0,
        pos4.y0 - 0.02,
        pos4.width,
        pos4.height
    ])

    plt.tight_layout(rect=[0, 0, 0.9, 0.95])
    fig.suptitle(name, fontsize=12, fontfamily="Times New Roman")
    plt.show()


def render_robot_frame(ax, joint_angles: np.ndarray, 
                      lengths: np.ndarray = None,
                      n_points: int = 50,
                      colors=None):
    """
    Render robot configuration on given matplotlib 3D axis.
    Used for both static visualization and animation frames.
    
    Args:
        ax: Matplotlib 3D axis
        joint_angles: (N, 2) array where each row is [theta, phi]
        lengths: (N,) array of segment lengths
        n_points: Number of interpolation points per segment
        colors: List of RGB tuples for segment colors
    """
    if lengths is None:
        lengths = np.array([151, 151, 118], dtype=float) * 1e-3
    
    if colors is None:
        colors = [
            (41 / 255, 127 / 255, 203 / 255),  # Blue
            (230 / 255, 159 / 255, 0 / 255),   # Orange
            (0 / 255, 158 / 255, 115 / 255)    # Green
        ]
    
    # Calculate base transformation for each segment
    T_bases = [np.eye(4)]
    for (θ, φ), L in zip(joint_angles, lengths):
        T_bases.append(T_bases[-1] @ trans_joint_to_task(θ, φ, L))
    
    # Draw segment curves
    all_seg_pts = []
    for i, ((θ, φ), L) in enumerate(zip(joint_angles, lengths)):
        s_list = np.linspace(0, L, n_points)
        seg_pts = []
        for s in s_list:
            θ_s = θ / L * s
            P = T_bases[i] @ trans_joint_to_task(θ_s, φ, s)
            seg_pts.append(P[:3, 3])
        seg_pts = np.vstack(seg_pts)
        all_seg_pts.append(seg_pts)
        ax.plot(seg_pts[:, 0], seg_pts[:, 1], seg_pts[:, 2],
                lw=5, color=colors[i])
    
    # End effector marker
    end = T_bases[-1][:3, 3]
    ax.scatter(*end, s=70, c='r', marker='*')
    
    # Draw cross-section disks
    pts = np.vstack(all_seg_pts)
    dists = np.linalg.norm(pts[1:] - pts[:-1], axis=1)
    s_total = np.concatenate([[0], np.cumsum(dists)])
    steps = np.arange(0, s_total[-1], 0.02)  # Every 20mm (was 0.04 = 40mm)
    seg_bounds = np.concatenate([[0], np.cumsum(lengths)])
    
    R = 0.03
    h2 = 0.004
    theta_circle = np.linspace(0, 2 * np.pi, 20)
    
    for ds in steps:
        idx = np.searchsorted(s_total, ds)
        if idx >= len(pts):
            continue
        c = pts[idx]
        ax.scatter(c[0], c[1], c[2], c='k', s=5)
        
        # Calculate tangent direction
        if idx < len(pts) - 1:
            t = pts[idx + 1] - pts[idx]
        else:
            t = pts[idx] - pts[idx - 1]
        t /= np.linalg.norm(t)
        
        # Construct orthogonal basis
        ref = np.array([0, 0, 1])
        if abs(np.dot(t, ref)) > 0.9:
            ref = np.array([0, 1, 0])
        u = np.cross(t, ref)
        u /= np.linalg.norm(u)
        v = np.cross(t, u)
        
        # Create disk
        top = np.array([c + t * h2 + R * (np.cos(th) * u + np.sin(th) * v) for th in theta_circle])
        bot = np.array([c - t * h2 + R * (np.cos(th) * u + np.sin(th) * v) for th in theta_circle])
        
        seg_idx = np.searchsorted(seg_bounds, ds, side='right') - 1
        facecol = (*colors[seg_idx], 0.15)
        
        faces = [top.tolist(), bot[::-1].tolist()]
        for k in range(len(theta_circle) - 1):
            faces.append([
                top[k].tolist(), top[k + 1].tolist(),
                bot[k + 1].tolist(), bot[k].tolist()
            ])
        
        poly = Poly3DCollection(faces, facecolors=facecol, edgecolors='k', linewidths=0.1)
        ax.add_collection3d(poly)


def setup_3d_axis(ax, title="MuxArm"):
    """
    Setup 3D axis with proper limits and labels.
    
    Args:
        ax: Matplotlib 3D axis
        title: Plot title
    """
    ax.set_xlim(-0.25, 0.25)
    ax.set_ylim(-0.25, 0.25)
    ax.set_zlim(0, 0.5)
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title(title)
    ax.view_init(elev=30, azim=45)
    ax.zaxis.set_major_locator(MaxNLocator(nbins=4))
    ax.set_box_aspect([1, 1, 1])
