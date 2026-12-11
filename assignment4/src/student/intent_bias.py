"""Stronger radial spring bounded by the surgeon's outward request."""
import numpy as np


GUARDED_STIFFNESS_N_PER_MM = 0.28
GUARDED_FORCE_CAP_N = 2.4
INSERTION_FORCE_TOL_N = 1e-10


def guarded_spring(scene, p_R, hand_force_R, base_bias_R):
    """Return the radial bias in robot coordinates, in newtons.

    During insertion, the added bias can cancel the outward component of
    the hand force. The original spring remains active otherwise.
    """
    tube_rotation = scene.F_tube.R.matrix
    tip_tube = scene.to_tube(p_R)
    radius = np.linalg.norm(tip_tube[:2])
    if (
        not (-scene.L_tube <= tip_tube[2] <= 0.0)
        or radius < 1e-12
        or hand_force_R @ tube_rotation[:, 2] >= -INSERTION_FORCE_TOL_N
    ):
        return base_bias_R

    outward_axis = tube_rotation[:, :2] @ (tip_tube[:2] / radius)
    radial_request = float(hand_force_R @ outward_axis)
    base_magnitude = np.linalg.norm(base_bias_R)
    stronger_magnitude = min(GUARDED_STIFFNESS_N_PER_MM * radius, GUARDED_FORCE_CAP_N, radial_request)
    return -max(base_magnitude, stronger_magnitude) * outward_axis
