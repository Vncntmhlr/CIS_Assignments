"""Linearized containment of the tool shaft centerline in the finite tube."""
import numpy as np

from src.tools.evaluation import SHAFT_LENGTH
from src.tools.frames import skew

SHAFT_MARGIN_MM = 0.05


def shaft_endpoints(z_tip, z_axis, tube_length):
    """Return (shaft offset, sliding through a tube end plane) for both ends."""
    if abs(z_axis) < 1e-12:
        return [(0.0, False), (SHAFT_LENGTH, False)] if -tube_length <= z_tip <= 0 else []
    end_plane_offsets = sorted((-z_tip / z_axis, (-tube_length - z_tip) / z_axis))
    first, last = max(0.0, end_plane_offsets[0]), min(SHAFT_LENGTH, end_plane_offsets[1])
    if first > last:
        return []
    return [(first, first > 0.0), (last, last < SHAFT_LENGTH)]


def shaft_constraints(scene, p_R, tool_axis, J_p, J_angular, gamma):
    """Return G and h for the shaft inequalities G dq <= h.

    Point and angular Jacobians arrive in robot coordinates. The radial
    distance along the inserted segment is convex, so only its ends matter.
    """
    rotation = scene.F_tube.R.matrix
    local_tip = scene.to_tube(p_R)
    local_axis = rotation.T @ tool_axis
    rows, bounds = [], []
    for offset, slides in shaft_endpoints(local_tip[2], local_axis[2], scene.L_tube):
        if offset == 0.0:
            continue  # covered by the tip fixture
        local_point = local_tip + offset * local_axis
        radial = local_point[:2]
        radius = np.linalg.norm(radial)
        if radius < 1e-12:
            continue  # radial direction undefined, with full clearance
        point_J = rotation.T @ (J_p - skew(offset * tool_axis) @ J_angular)
        if slides:
            # Vary the shaft offset to keep this intersection on the end plane.
            point_J -= np.outer(local_axis / local_axis[2], point_J[2])
        rows.append((radial / radius) @ point_J[:2])
        bounds.append(gamma * max(scene.r_tube - SHAFT_MARGIN_MM - radius, 0.0))
    return np.array(rows).reshape(-1, 6), np.array(bounds)
