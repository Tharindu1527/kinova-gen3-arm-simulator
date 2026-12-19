"""Kinematics of the Kinova Gen3 7-DOF robot arm.

The forward kinematic model is built from joint-to-joint homogeneous
transformation matrices (HTMs) derived by hand in Maple from the robot's
dimensions. A second model built from Kinova's published classic DH table is
kept only as an independent cross-check (see tests/test_kinematics.py).

Units: metres and radians.
"""
from __future__ import annotations

import numpy as np

# ---------------------------------------------------------------------------
# Robot description
# ---------------------------------------------------------------------------
N_JOINTS = 7

# Link dimensions (m), from the Kinova Gen3 user guide.
L1, L2, L3, L4 = 0.1564, 0.1284, 0.0054, 0.0064
L5, L6, L7, L8 = 0.2104, 0.2104, 0.0064, 0.0064
L9, L10, L11, L12 = 0.2084, 0.1059, 0.1059, 0.0615

# Joint limits (rad). Joints 1, 3, 5 and 7 can turn continuously; they are
# limited to +/-180 deg here only to keep the sliders and the IK well behaved.
_DEG = np.pi / 180.0
JOINT_LIMITS = np.array(
    [
        [-180.0, 180.0],
        [-128.9, 128.9],
        [-180.0, 180.0],
        [-147.8, 147.8],
        [-180.0, 180.0],
        [-120.3, 120.3],
        [-180.0, 180.0],
    ]
) * _DEG

# Joints without hard stops (0-based): 1, 3, 5, 7
CONTINUOUS = np.array([0, 2, 4, 6])

# Named poses (deg)
PRESETS_DEG = {
    "zero": [0, 0, 0, 0, 0, 0, 0],
    "home": [0, 15, 180, -130, 0, 55, 90],
    "reach": [30, 45, 0, 60, 0, 60, 0],
}

FRAME_NAMES = ["Base", "J1", "J2", "J3", "J4", "J5", "J6", "J7", "End effector"]


# ---------------------------------------------------------------------------
# Forward kinematics (hand-derived HTMs)
# ---------------------------------------------------------------------------
def joint_htms(q: np.ndarray) -> list[np.ndarray]:
    """Return the 8 relative HTMs: base->1, 1->2, ..., 7->end effector."""
    t1, t2, t3, t4, t5, t6, t7 = q
    c, s = np.cos, np.sin
    return [
        np.array([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, L1], [0, 0, 0, 1]], dtype=float),
        np.array([[c(t1), 0, s(t1), -s(t1) * L3], [s(t1), 0, -c(t1), c(t1) * L3], [0, 1, 0, -L2], [0, 0, 0, 1]]),
        np.array([[c(t2), 0, -s(t2), s(t2) * L5], [s(t2), 0, c(t2), -c(t2) * L5], [0, -1, 0, -L4], [0, 0, 0, 1]]),
        np.array([[c(t3), 0, s(t3), -s(t3) * L7], [s(t3), 0, -c(t3), c(t3) * L7], [0, 1, 0, -L6], [0, 0, 0, 1]]),
        np.array([[c(t4), 0, -s(t4), s(t4) * L9], [s(t4), 0, c(t4), -c(t4) * L9], [0, -1, 0, -L8], [0, 0, 0, 1]]),
        np.array([[c(t5), 0, s(t5), 0], [s(t5), 0, -c(t5), 0], [0, 1, 0, -L10], [0, 0, 0, 1]]),
        np.array([[c(t6), 0, -s(t6), s(t6) * L11], [s(t6), 0, c(t6), -c(t6) * L11], [0, -1, 0, 0], [0, 0, 0, 1]]),
        np.array([[c(t7), s(t7), 0, 0], [s(t7), -c(t7), 0, 0], [0, 0, -1, -L12], [0, 0, 0, 1]]),
    ]


def frames(q) -> list[np.ndarray]:
    """Cumulative transforms of every frame in the base frame (9 matrices)."""
    q = np.asarray(q, dtype=float)
    T = np.eye(4)
    out = [T]
    for A in joint_htms(q):
        T = T @ A
        out.append(T)
    return out


def fk(q) -> np.ndarray:
    """End-effector pose (4x4) in the base frame."""
    return frames(q)[-1]


# ---------------------------------------------------------------------------
# Cross-check model: Kinova's classic DH table
# ---------------------------------------------------------------------------
def _dh(theta, d, a, alpha):
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array(
        [[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]]
    )


def dh_table(q) -> list[tuple[float, float, float, float]]:
    """Rows of (theta, d, a, alpha) for the classic DH convention."""
    q = np.asarray(q, dtype=float)
    p = np.pi
    return [
        (0.0, 0.0, 0.0, p),
        (q[0], -(L1 + L2), 0.0, p / 2),
        (q[1] + p, -(L3 + L4), 0.0, p / 2),
        (q[2] + p, -(L5 + L6), 0.0, p / 2),
        (q[3] + p, -(L7 + L8), 0.0, p / 2),
        (q[4] + p, -(L9 + L10), 0.0, p / 2),
        (q[5] + p, 0.0, 0.0, p / 2),
        (q[6] + p, -(L11 + L12), 0.0, p),
    ]


def fk_dh(q) -> np.ndarray:
    T = np.eye(4)
    for row in dh_table(q):
        T = T @ _dh(*row)
    return T


# ---------------------------------------------------------------------------
# Differential kinematics
# ---------------------------------------------------------------------------
def jacobian(q) -> np.ndarray:
    """6x7 geometric Jacobian [v; w] of the end effector, all joints revolute.

    Each joint HTM has the form Rz(theta_i) * (constant part), so joint i
    turns about the z-axis of the frame just before its HTM. With
    F = frames(q) (F[0] = base, F[1] = after the fixed base->1 transform),
    joint i (0-based) uses the axis z and origin o of F[i + 1].
    """
    F = frames(q)
    o_e = F[-1][:3, 3]
    J = np.zeros((6, N_JOINTS))
    for i in range(N_JOINTS):
        z = F[i + 1][:3, 2]
        o = F[i + 1][:3, 3]
        J[:3, i] = np.cross(z, o_e - o)
        J[3:, i] = z
    return J


def manipulability(J: np.ndarray) -> float:
    """Yoshikawa manipulability index w = sqrt(det(J J^T))."""
    return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))


def singular_values(J: np.ndarray) -> np.ndarray:
    return np.linalg.svd(J, compute_uv=False)


# ---------------------------------------------------------------------------
# Orientation helpers
# ---------------------------------------------------------------------------
def rot_to_rpy(R: np.ndarray) -> np.ndarray:
    """Roll-pitch-yaw (ZYX) angles in radians."""
    sy = np.hypot(R[0, 0], R[1, 0])
    if sy > 1e-9:
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:  # gimbal lock
        roll = np.arctan2(-R[1, 2], R[1, 1])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = 0.0
    return np.array([roll, pitch, yaw])


def rpy_to_rot(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _rot_error(R_target: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Axis-angle vector that rotates R onto R_target (base frame)."""
    Re = R_target @ R.T
    cos_a = np.clip((np.trace(Re) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    if np.pi - angle < 1e-6:  # 180 deg: use the diagonal
        axis = np.sqrt(np.maximum((np.diag(Re) + 1.0) / 2.0, 0.0))
        axis *= np.sign(v + 1e-12)
        return axis * angle
    return v / (2.0 * np.sin(angle)) * angle


# ---------------------------------------------------------------------------
# Inverse kinematics: damped least squares
# ---------------------------------------------------------------------------
def clamp(q: np.ndarray) -> np.ndarray:
    return np.clip(q, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])


def wrap(q: np.ndarray) -> np.ndarray:
    return (q + np.pi) % (2 * np.pi) - np.pi


def ik(
    target_pos,
    q0,
    target_rpy=None,
    max_iter: int = 300,
    tol_pos: float = 1e-4,
    tol_rot: float = 1e-3,
    damping: float = 0.05,
):
    """Solve for joint angles that place the end effector at target_pos
    (and target_rpy if given). Returns (q, converged, iterations, pos_err, rot_err).
    """
    q = clamp(wrap(np.asarray(q0, dtype=float)))
    p_t = np.asarray(target_pos, dtype=float)
    R_t = rpy_to_rot(target_rpy) if target_rpy is not None else None
    lam2 = damping**2
    pos_err = rot_err = np.inf
    for it in range(1, max_iter + 1):
        T = fk(q)
        e_p = p_t - T[:3, 3]
        pos_err = float(np.linalg.norm(e_p))
        J = jacobian(q)
        if R_t is None:
            e, Jr, rot_err = e_p, J[:3], 0.0
        else:
            e_r = _rot_error(R_t, T[:3, :3])
            rot_err = float(np.linalg.norm(e_r))
            e, Jr = np.concatenate([e_p, e_r]), J
        if pos_err < tol_pos and rot_err < tol_rot:
            return q, True, it, pos_err, rot_err
        # dq = J^T (J J^T + lambda^2 I)^-1 e
        dq = Jr.T @ np.linalg.solve(Jr @ Jr.T + lam2 * np.eye(Jr.shape[0]), e)
        step = np.linalg.norm(dq)
        if step > 0.3:  # limit the step size for stability
            dq *= 0.3 / step
        q = clamp(wrap(q + dq))
    return q, False, max_iter, pos_err, rot_err


# ---------------------------------------------------------------------------
# Trajectory planning: quintic polynomial in joint space
# ---------------------------------------------------------------------------
def quintic_trajectory(q_start, q_end, duration: float = 2.0, steps: int = 60):
    """Joint-space path with zero velocity and acceleration at both ends.

    s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, tau = t / T.
    Returns (times, q_samples, qd_samples).
    """
    q_s = np.asarray(q_start, dtype=float)
    dq = np.asarray(q_end, dtype=float) - q_s
    # continuous joints take the shortest way round; limited joints must not
    # wrap, or the path could pass outside their limits
    dq[CONTINUOUS] = wrap(dq[CONTINUOUS])
    t = np.linspace(0.0, duration, steps)
    tau = t / duration
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / duration
    q = q_s[None, :] + s[:, None] * dq[None, :]
    qd = sd[:, None] * dq[None, :]
    return t, q, qd
