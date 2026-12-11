"""Experimental wall-normal force conditioning. Keep the hand's axial intent."""
import numpy as np

from .virtual_fixtures import MINIMUM_CLEARANCE_MM


def _proximity(clearance, full_distance, fade_distance):
    u = np.clip((fade_distance - clearance) / (fade_distance - full_distance), 0.0, 1.0)
    return u*u*(3.0 - 2.0*u)


def near_wall_bias(scene, point, hand, spring, settings):
    """Add radial guidance where an obstacle and the wall block an outward push."""
    local = scene.to_tube(point)
    radial = local.copy()
    radial[2] = 0.0
    radius = np.linalg.norm(radial)
    rotation = scene.F_tube.R.matrix
    if local[2] > 0.0 or local[2] < -scene.L_tube or radius < 1e-12:
        return spring
    if hand @ rotation[:, 2] >= 0.0:
        return spring

    wall_clearance = scene.r_tube - radius
    wall_gate = _proximity(wall_clearance, settings["wall_full_mm"], settings["wall_fade_mm"])
    if wall_gate == 0.0:
        return spring

    outward = rotation @ (radial / radius)
    radial_request = max(float(hand @ outward), 0.0)
    inward = -outward
    boost = suppress = 0.0
    for structure in scene:
        if structure.type not in ("B", "C"):
            continue
        clearance = structure.distance_at(point)
        anatomy_gate = _proximity(clearance, MINIMUM_CLEARANCE_MM + 0.5, settings["anatomy_fade_mm"])
        if anatomy_gate == 0.0:
            continue
        gradient = structure.gradient_at(point)
        if gradient @ inward < 0.0:
            suppress = max(suppress, anatomy_gate)
        elif gradient @ hand < 0.0:
            boost = max(boost, anatomy_gate)

    base_magnitude = np.linalg.norm(spring)
    # Extra assistance cancels at most the requested outward component.
    # Its force cap also scales down for low-force commands.
    # A small inward detour requires continuing outward and downward hand force.
    radial_target = (1.0 + settings["detour_fraction"]) * radial_request
    cancellation = min(radial_target, settings["cap_N"], 0.55*np.linalg.norm(hand))
    reduced = base_magnitude * (1.0 - wall_gate*suppress)
    extra = wall_gate * (1.0 - suppress) * boost * max(0.0, cancellation - base_magnitude)
    return (reduced + extra) * inward
