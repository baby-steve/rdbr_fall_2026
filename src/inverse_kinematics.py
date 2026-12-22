import numpy as np


def ik_double_pendulum(
    x: float, y: float, z: float, l1: float, l2: float
) -> tuple[float, float]:
    """
    Given some end point (x, y, z), find the two joint angles of the two joints
    using inverse kinematics (geometric approach). Note: elbow up configuration.
    """
    # Distance between base and (x, y, z)
    r = np.sqrt(x**2 + y**2 + z**2)

    # Find angles via trigometric relations and law of cossines.
    alpha = np.arcsin(z / r)
    beta = np.arccos((r**2 + l1**2 - l2**2) / (2 * l1 * r))
    gamma = np.arccos((l1**2 + l2**2 - r**2) / (2 * l1 * l2))

    # Use angles to find joint angles q1 and q2
    q1 = beta + (np.pi / 2) - alpha
    q2 = np.pi - gamma

    return q1, q2
