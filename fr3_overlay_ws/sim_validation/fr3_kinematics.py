"""FR3 forward kinematics / Jacobian, from franka_description's kinematics.yaml.

Exists so the nullspace posture optimiser in
`laparo_joint_velocity_controller.cpp` can be exercised without the robot. The
numbers below are the SAME ones libfranka's model library uses, so a result here
is about the control law, not about a re-derived robot.

Frame convention matches the URDF: for joint i the transform from link i-1 to
link i is  Trans(x, y, z) * RPY(r, p, y) * Rz(q_i).  `joint8` is the unactuated
flange offset.
"""

import numpy as np

# franka_description/robots/fr3/kinematics.yaml, verbatim.
# (x, y, z, roll, pitch, yaw); the joint rotates about the frame's own z after this.
_H = np.pi / 2.0
JOINT_ORIGINS = [
    (0.0, 0.0, 0.333, 0.0, 0.0, 0.0),      # joint1
    (0.0, 0.0, 0.0, -_H, 0.0, 0.0),        # joint2
    (0.0, -0.316, 0.0, _H, 0.0, 0.0),      # joint3
    (0.0825, 0.0, 0.0, _H, 0.0, 0.0),      # joint4
    (-0.0825, 0.384, 0.0, -_H, 0.0, 0.0),  # joint5
    (0.0, 0.0, 0.0, _H, 0.0, 0.0),         # joint6
    (0.088, 0.0, 0.0, _H, 0.0, 0.0),       # joint7
]
FLANGE_ORIGIN = (0.0, 0.0, 0.107, 0.0, 0.0, 0.0)  # joint8

# franka_description/robots/fr3/joint_limits.yaml, verbatim.
Q_LOWER = np.array([-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508])
Q_UPPER = np.array([2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508])
DQ_MAX = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
# position_based_velocity_limits
DQ_OFFSET = np.array([0.6520, 0.2500, 0.2005, 0.3542, 0.5738, 0.4885, 0.4592])
DQ_DECEL = np.array([6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0])
# libfranka rate_limiting.h
DDQ_MAX = np.full(7, 10.0 - 1e-3)
DDDQ_MAX = np.full(7, 5000.0 - 1e-3)
JOINT_VELOCITY_TOLERANCE = 1e-3  # kLimitEps, kTolNumberPacketsLost == 0


def rpy(roll, pitch, yaw):
    """Fixed-axis XYZ, i.e. Rz(yaw) @ Ry(pitch) @ Rx(roll) -- the URDF convention."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def transform(x, y, z, roll, pitch, yaw):
    out = np.eye(4)
    out[:3, :3] = rpy(roll, pitch, yaw)
    out[:3, 3] = (x, y, z)
    return out


def rot_z(angle):
    out = np.eye(4)
    c, s = np.cos(angle), np.sin(angle)
    out[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return out


def f_t_ee(ne_t_ee_z=-0.317, f_t_ne_z=0.2):
    """Flange -> tool tip, as the robot holds it after set_tcp_frame.

    Desk carries F_T_NE (z = f_t_ne_z, rpy 180/0/135); the controller pushes
    NE_T_EE = Trans(0, 0, ne_t_ee_z) on top. Negative because NE is roll-flipped,
    so the two add up to 517 mm of reach -- the same for both tools since the
    2026-09-03 instrument swap.
    """
    f_t_ne = transform(0.0, 0.0, f_t_ne_z, np.pi, 0.0, 3.0 * np.pi / 4.0)
    ne_t_ee = transform(0.0, 0.0, ne_t_ee_z, 0.0, 0.0, 0.0)
    return f_t_ne @ ne_t_ee


# The origin transforms do not depend on q, so building them once turns
# link_frames() from ~30 small matrix constructions into 8 matmuls. The whole
# validation is a Python loop at 1 kHz, so this is the difference between
# minutes and an hour.
_ORIGINS = np.array([transform(*origin) for origin in JOINT_ORIGINS])
_FLANGE = transform(*FLANGE_ORIGIN)


def link_frames(q, tip=None):
    """Base-frame poses of joints 1..7, the flange, and (if given) the tool tip.

    Returns a (9, 4, 4) array indexed [joint1..joint7, flange, tip].
    """
    out = np.empty((9, 4, 4))
    t = np.eye(4)
    for i in range(7):
        c, s = np.cos(q[i]), np.sin(q[i])
        origin = _ORIGINS[i]
        # t @ origin @ Rz(q): Rz only mixes the first two columns, so apply it
        # directly instead of building a 4x4 for it.
        t = t @ origin
        col0 = t[:, 0] * c + t[:, 1] * s
        col1 = t[:, 1] * c - t[:, 0] * s
        t = np.column_stack((col0, col1, t[:, 2], t[:, 3]))
        out[i] = t
    t = t @ _FLANGE
    out[7] = t
    out[8] = t if tip is None else t @ tip
    return out


def fk(q, tip=None):
    """Base -> tool tip (or flange when `tip` is None)."""
    return link_frames(q, tip)[8]


def jacobian_from_frames(frames):
    """6x7 Jacobian at frames[8], expressed in the base frame.

    Row block 0:3 is the velocity of the TIP ORIGIN, 3:6 the angular velocity --
    the same convention as libfranka's zeroJacobian(kEndEffector) and therefore
    the same convention the Cartesian velocity command uses.
    """
    p_tip = frames[8][:3, 3]
    axes = frames[:7, :3, 2]                 # joint i rotates about its own z
    origins = frames[:7, :3, 3]
    jac = np.empty((6, 7))
    jac[:3] = np.cross(axes, p_tip - origins).T
    jac[3:] = axes.T
    return jac


def zero_jacobian(q, tip=None):
    return jacobian_from_frames(link_frames(q, tip))


def manipulability(jac):
    """sqrt(det(J J^T)). Mixes m/s and rad/s exactly as franka's own does."""
    return float(np.sqrt(max(0.0, np.linalg.det(jac @ jac.T))))


def joint_margins(q):
    """Distance to the nearer stop, per joint."""
    return np.minimum(q - Q_LOWER, Q_UPPER - q)


def elbow_up(q, up_axis=(0.0, 0.0, 1.0)):
    """How far the elbow sticks out of the shoulder->wrist line, along `up_axis`.

    Normalised by the shoulder->elbow distance, so it lands in [-1, 1] and is
    scale free: +1 is the elbow straight up, 0 sideways, -1 hanging under the arm.
    No singularity -- |p_elbow - p_shoulder| is ~0.36 m for every FR3 pose.
    """
    frames = link_frames(q)
    p_shoulder = frames[1][:3, 3]
    p_elbow = frames[3][:3, 3]
    p_wrist = frames[5][:3, 3]
    arm = p_elbow - p_shoulder
    reach = np.linalg.norm(arm)
    if reach < 1e-9:
        return 0.0
    chord = p_wrist - p_shoulder
    chord_norm = np.linalg.norm(chord)
    if chord_norm < 1e-9:
        return 0.0
    chord = chord / chord_norm
    perpendicular = arm - np.dot(arm, chord) * chord
    return float(np.dot(perpendicular, np.asarray(up_axis)) / reach)


def joint_velocity_envelope(q):
    """FR3's position-dependent velocity limits, exactly as libfranka computes them.

    (franka/joint_velocity_limits.cpp getUpper/getLowerJointVelocityLimits.)
    Both bounds go slightly NEGATIVE/POSITIVE past the stop, which is what makes
    a joint that has overshot get pushed back rather than merely held.
    """
    upper = np.minimum(
        DQ_MAX,
        np.maximum(0.0, -DQ_OFFSET + np.sqrt(np.maximum(0.0, 2.0 * DQ_DECEL * (Q_UPPER - q)))),
    ) - JOINT_VELOCITY_TOLERANCE
    lower = np.maximum(
        -DQ_MAX,
        np.minimum(0.0, DQ_OFFSET - np.sqrt(np.maximum(0.0, 2.0 * DQ_DECEL * (q - Q_LOWER)))),
    ) + JOINT_VELOCITY_TOLERANCE
    return lower, upper


def ik(target, q_seed, tip=None, iterations=500, tolerance=1e-6):
    """Damped least squares IK onto a full 4x4 tip pose. Test fixture only."""
    q = np.array(q_seed, dtype=float)
    for _ in range(iterations):
        current = fk(q, tip)
        error = np.zeros(6)
        error[:3] = target[:3, 3] - current[:3, 3]
        r = target[:3, :3] @ current[:3, :3].T
        angle = np.arccos(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0))
        if angle > 1e-9:
            axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
            error[3:] = axis / (2.0 * np.sin(angle)) * angle
        if np.linalg.norm(error) < tolerance:
            break
        jac = zero_jacobian(q, tip)
        q = q + jac.T @ np.linalg.solve(jac @ jac.T + 1e-6 * np.eye(6), error)
        q = np.clip(q, Q_LOWER, Q_UPPER)
    return q
