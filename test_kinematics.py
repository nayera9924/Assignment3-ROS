import sys
import numpy as np

sys.path.insert(0, 'src/pick_and_place_controller')

from pick_and_place_controller.kinematics import (
    forward_kinematics,
    inverse_kinematics
)

tests = [
    (0.2, 0.3, -0.5, 0.2),
    (-0.4, 0.5, -0.6, 0.3),
    (0.6, -0.2, 0.4, -0.1),
]

for original in tests:
    T = forward_kinematics(*original)

    x, y, z = T[:3, 3]
    phi = sum(original[1:])

    recovered = inverse_kinematics(
        x, y, z, phi, elbow_up=False
    )

    T2 = forward_kinematics(*recovered)

    position_error = np.linalg.norm(T[:3, 3] - T2[:3, 3])
    rotation_error = np.linalg.norm(T[:3, :3] - T2[:3, :3])

    print("Original:", original)
    print("Recovered:", recovered)
    print("Position error:", position_error)
    print("Rotation error:", rotation_error)
    print("--------------------")
