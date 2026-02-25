
from .robot import robot
import numpy as np
from typing import Optional
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from typing import Tuple

def cross_matrix(p: np.ndarray) -> np.ndarray:
    """Return the cross product matrix of vector ``p``."""
    return np.array(
        [
            [0.0, -p[2], p[1]],
            [p[2], 0.0, -p[0]],
            [-p[1], p[0], 0.0],
        ]
    )


def trans_joint_to_task(theta: float, phi: float, l: float) -> np.ndarray:
    """Transformation from joint to task space for a single segment."""
    sth = np.sin(theta)
    cth = np.cos(theta)
    sph = np.sin(phi)
    cph = np.cos(phi)

    if theta != 0:
        T = np.array(
            [
                [cph**2 * cth + sph**2, sph * cph * (cth - 1), cph * sth, l * cph * (1 - cth) / theta],
                [sph * cph * (cth - 1), cph**2 + sph**2 * cth, sph * sth, l * sph * (1 - cth) / theta],
                [-cph * sth, -sph * sth, cth, l * sth / theta],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
    else:
        T = np.array(
            [
                [cph**2 * cth + sph**2, sph * cph * (cth - 1), cph * sth, 0.0],
                [sph * cph * (cth - 1), cph**2 + sph**2 * cth, sph * sth, 0.0],
                [-cph * sth, -sph * sth, cth, l],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
    return T


def single_jaco_wk(the: float, phi: float) -> np.ndarray:
    """Local angular velocity Jacobian."""
    return np.array(
        [
            [-np.sin(phi), -np.cos(phi) * np.sin(the)],
            [np.cos(phi), -np.sin(phi) * np.sin(the)],
            [0.0, 1 - np.cos(the)],
        ]
    )


def single_jaco_vk(theta: float, phi: float, l: float) -> np.ndarray:
    """Local linear velocity Jacobian."""
    cth = np.cos(theta)
    sth = np.sin(theta)
    cph = np.cos(phi)
    sph = np.sin(phi)

    if theta != 0:
        a11 = l * cph * sth / theta - l * cph * (1 - cth) / (theta ** 2)
        a12 = -l * sph * (1 - cth) / theta
        a21 = l * sph * sth / theta - l * sph * (1 - cth) / (theta ** 2)
        a22 = l * cph * (1 - cth) / theta
        a31 = l * cth / theta - l * sth / (theta ** 2)
        a32 = 0.0
    else:
        a11 = cph * l / 2
        a12 = 0.0
        a21 = sph * l / 2
        a22 = 0.0
        a31 = 0.0
        a32 = 0.0

    return np.array([[a11, a12], [a21, a22], [a31, a32]])


def Gw(R_j: np.ndarray, Jw_j: np.ndarray, J_wk: np.ndarray) -> np.ndarray:
    return Jw_j + R_j @ J_wk


def Gv(
    R_j: np.ndarray, plcl_i: np.ndarray, Jw_j: np.ndarray, Jv_j: np.ndarray, J_vk: np.ndarray
) -> np.ndarray:
    pn = cross_matrix(R_j @ plcl_i)
    return Jv_j - pn @ Jw_j + R_j @ J_vk



def jaco_joint_to_task(joint_angle: np.ndarray, l: Optional[np.ndarray] = None) -> np.ndarray:

    """Jacobian from joint space to task space."""
    if l is None:
        l = robot.l

    the = joint_angle[:, 0]
    phi = joint_angle[:, 1]
    n_seg = len(the)

    R_prev = np.eye(3)
    w = [np.zeros((3, 2 * n_seg))]
    v = [np.zeros((3, 2 * n_seg))]

    for i in range(n_seg):
        T = trans_joint_to_task(the[i], phi[i], l[i])
        R_i = T[:3, :3]
        pl_i = T[:3, 3]

        wl_local = single_jaco_wk(the[i], phi[i])
        vl_local = single_jaco_vk(the[i], phi[i], l[i])

        zeros_left = np.zeros((3, 2 * i))
        zeros_right = np.zeros((3, 2 * (n_seg - i - 1)))
        wl_full = np.hstack([zeros_left, wl_local, zeros_right])
        vl_full = np.hstack([zeros_left, vl_local, zeros_right])

        w.append(Gw(R_prev, w[i], wl_full))
        v.append(Gv(R_prev, pl_i, w[i], v[i], vl_full))
        R_prev = R_prev @ R_i

    J = np.vstack([v[-1], w[-1]])
    return J


def fk_joint_to_task(joint_angle: np.ndarray) -> np.ndarray:
    """Forward kinematics from joint angles to end-effector pose."""
    the = joint_angle[:, 0]
    phi = joint_angle[:, 1]

    T = np.eye(4)
    for th, ph, L in zip(the, phi, robot.l):
        T = T @ trans_joint_to_task(th, ph, L)
    return T




def generate_random_angles() -> np.ndarray:
    q_random = np.zeros((robot.N, 2))
    for i in range(robot.N):
        q_random[i, 0] = robot.thelim[0] + (robot.thelim[1] - robot.thelim[0]) * np.random.rand()
        q_random[i, 1] = robot.philim[0] + (robot.philim[1] - robot.philim[0]) * np.random.rand()
    return q_random


def is_repeated(q: np.ndarray, q_set: np.ndarray) -> bool:
    for k in range(q_set.shape[2]):
        if np.array_equal(q, q_set[:, :, k]):
            return True
    return False


def is_qsolution_flexible(q: np.ndarray, cubeInfo, cylinderInfo, sphereInfo) -> bool:
    if not cubeInfo["exist"]:
        for i in range(robot.N):
            theta = q[i, 0]
            phi = q[i, 1]
            if (
                theta < robot.thelim[0]
                or theta > robot.thelim[1]
                or phi < robot.philim[0]
                or phi > robot.philim[1]
            ):
                return False
    return True


def generate_k_prime(q_start: np.ndarray, k: np.ndarray, r: float) -> np.ndarray:
    """Simple helper used by IK (approximation of missing MATLAB function)."""
    return q_start + r * (k - q_start)

def ik_task2joint(q_start: np.ndarray, Td: np.ndarray, mode: int) -> np.ndarray:
    lamda = 1.0
    ilimit = 100
    delta_p = 1e-10
    delta_o = np.deg2rad(1e-10)
    q_solve = np.zeros_like(q_start)

    if mode == 1:
        for _ in range(ilimit):
            Tc = fk_joint_to_task(q_start)
            ep = Td[:3, 3] - Tc[:3, 3]
            eo = 0.5 * (
                np.cross(Tc[:3, 0], Td[:3, 0])
                + np.cross(Tc[:3, 1], Td[:3, 1])
                + np.cross(Tc[:3, 2], Td[:3, 2])
            )
            epo = np.concatenate([ep, eo])
            if np.all(np.abs(epo) < np.concatenate([np.ones(3) * delta_p, np.ones(3) * delta_o])):
                q_solve = q_start
                break
            J = jaco_joint_to_task(q_start, robot.l)
            Jinv = np.linalg.pinv(J)
            deta_q = lamda * Jinv @ epo
            dq = deta_q.reshape(robot.N, 2)
            q_start = q_start + dq
            for i in range(robot.N):
                if abs(q_start[i, 0]) > robot.thelim[1]:
                    q_start[i, 0] = np.sign(q_start[i, 0]) * robot.thelim[1]
        q_solve = q_start
    else:
        pref = Td.reshape(3, 1)
        for _ in range(ilimit):
            Tc = fk_joint_to_task(q_start)
            p = Tc[:3, 3]
            perr = pref.flatten() - p
            err = np.linalg.norm(perr)
            if err <= 1e-3:
                q_solve = q_start
                break
            J = jaco_joint_to_task(q_start, robot.l)
            Jinv = np.linalg.pinv(J[:3, :])
            deta_q = lamda * Jinv @ perr
            dq = deta_q.reshape(robot.N, 2)
            k = generate_random_angles()
            k_prime = generate_k_prime(q_start, k, 0.05 * np.random.rand())
            mju = k_prime - q_start
            r_mju = mju.reshape(-1)
            n = J[:3, :].shape[1]
            I = np.eye(n)
            null_space_variance = (I - Jinv @ J[:3, :]) @ r_mju
            r_null_space_variance = null_space_variance.reshape(robot.N, 2)
            q_start = q_start + dq + r_null_space_variance
            for i in range(robot.N):
                if abs(q_start[i, 0]) > robot.thelim[1]:
                    q_start[i, 0] = np.sign(q_start[i, 0]) * robot.thelim[1]
        q_solve = q_start
    return q_solve

def ikk_worker(q0, Td):
    """Worker function for parallel IK computation."""
    return ik_task2joint(q0, Td, 1)

def iku_task2joint(
    qc: np.ndarray, Td: np.ndarray,
    cubeInfo, cylinderInfo, sphereInfo,
    choice: int,
    num_samples: int = 100,
    batch_size: int = 800
) -> np.ndarray:
    """
    Parallel inverse kinematics solver with multiple random initializations.
    
    Args:
        qc: Current joint configuration
        Td: Target pose (4x4 transformation matrix)
        cubeInfo, cylinderInfo, sphereInfo: Obstacle information
        choice: Solution selection mode
        num_samples: Number of IK solutions to sample
        batch_size: Batch size for parallel computation
        
    Returns:
        Best joint configuration closest to qc
    """
    qc_flat = qc.ravel()
    dof = qc_flat.size

    # Preallocate solution storage
    sols = np.zeros((num_samples, dof))
    best_idx = 0
    best_dist = np.inf
    count = 0

    with ProcessPoolExecutor() as pool:
        while count < num_samples:
            # Submit batch of IK tasks
            futures = {
                pool.submit(ikk_worker, generate_random_angles(), Td): None
                for _ in range(batch_size)
            }
            # Collect results asynchronously
            for fut in as_completed(futures):
                q_sol = fut.result()
                # Filter by feasibility
                if choice == 1 and not is_qsolution_flexible(q_sol, cubeInfo, cylinderInfo, sphereInfo):
                    continue
                flat = q_sol.ravel()
                dist = np.linalg.norm(flat - qc_flat)
                # Store solution
                sols[count] = flat
                # Update best solution
                if dist < best_dist:
                    best_dist, best_idx = dist, count
                count += 1
                # Early termination if enough samples collected
                if count >= num_samples:
                    break
    # Reshape best solution back to original shape
    return sols[best_idx].reshape(qc.shape)