import numpy as np
import math

# Robot dimensions in meters
BASE = 0.071
L1 = 0.100
L2 = 0.128
L3 = 0.070
EE = 0.110


def dh_transform(theta, d, a, alpha):
    """
    Standard Denavit-Hartenberg transformation.
    Angles are in radians.
    """

    ct = math.cos(theta)
    st = math.sin(theta)
    ca = math.cos(alpha)
    sa = math.sin(alpha)

    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0,        sa,       ca,      d],
        [0,         0,        0,      1]
    ])


def forward_kinematics(q1, q2, q3, q4):
    """
    Calculate the end-effector transformation matrix
    using the proposed DH convention.
    """

    T01 = dh_transform(q1, BASE, 0.0, math.pi / 2)
    T12 = dh_transform(q2, 0.0, L1, 0.0)
    T23 = dh_transform(q3, 0.0, L2, 0.0)
    T34 = dh_transform(q4, 0.0, L3, 0.0)
    T4E = dh_transform(0.0, 0.0, EE, 0.0)

    Ttotal = T01 @ T12 @ T23 @ T34 @ T4E

    return Ttotal


def get_end_effector_position(q1, q2, q3, q4):
    T = forward_kinematics(q1, q2, q3, q4)

    return (
        float(T[0, 3]),
        float(T[1, 3]),
        float(T[2, 3])
    )


def inverse_kinematics(x, y, z, phi=0.0, elbow_up=True):
    """
    Geometric IK for the proposed 4-DOF arm.

    x, y, z: target position in meters.
    phi: desired arm orientation in the vertical plane (radians).
    """

    # Base rotation
    q1 = math.atan2(y, x)

    # Convert target to the arm plane
    r = math.sqrt(x**2 + y**2)
    h = z - BASE

    # Remove end-effector length
    wrist_r = r - EE * math.cos(phi)
    wrist_h = h - EE * math.sin(phi)

    # Remove L3 to obtain the target for the first two links
    target_r = wrist_r - L3 * math.cos(phi)
    target_h = wrist_h - L3 * math.sin(phi)

    # Cosine rule for L1 and L2
    D = (
        target_r**2 + target_h**2 - L1**2 - L2**2
    ) / (2.0 * L1 * L2)

    if D < -1.0 or D > 1.0:
        raise ValueError("Target is outside the reachable workspace")

    D = max(-1.0, min(1.0, D))

    if elbow_up:
        q3 = math.acos(D)
    else:
        q3 = -math.acos(D)

    q2 = (
        math.atan2(target_h, target_r)
        - math.atan2(
            L2 * math.sin(q3),
            L1 + L2 * math.cos(q3)
        )
    )

    q4 = phi - q2 - q3

    return q1, q2, q3, q4
