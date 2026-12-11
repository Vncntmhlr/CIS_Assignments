"""Stronger radial spring bounded by the surgeon's outward request."""
import numpy as np


def guarded_spring(scene, point, hand, spring, outward_multiplier):
    """Apply extra centering only during hand-driven insertion and outward push."""
    tube_rotation = scene.F_tube.R.matrix
    local = scene.to_tube(point)
    radius = np.linalg.norm(local[:2])
    if not (-scene.L_tube <= local[2] <= 0.0) or radius < 1e-12 or hand @ tube_rotation[:, 2] >= -1e-10:
        return spring
    outward_axis = tube_rotation[:, :2] @ (local[:2] / radius)
    radial_request = float(hand @ outward_axis)
    base_magnitude = np.linalg.norm(spring)
    stronger_magnitude = min(0.28 * radius, 2.4, outward_multiplier * radial_request)
    return -max(base_magnitude, stronger_magnitude) * outward_axis
