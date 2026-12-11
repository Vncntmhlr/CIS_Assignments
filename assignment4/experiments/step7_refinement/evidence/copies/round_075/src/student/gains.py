"""
YOUR CODE -- admittance gain functions kappa_S (handout "Cooperative control").

Free-space admittance law:  v_RT = kappa_A(x) phi_T, with
kappa_A(free space) * phi_max ~= 25 mm/s.

You design one gain curve per structure S as a function of the distance
d = D_S(x_S). It is usually easiest to think in speeds: since ||phi|| <= phi_max,
    kappa_S(d) = v_S(d) / phi_max
bounds the desired tip speed by v_S(d). Write v_S(d) in speed_limit(); the other
functions follow from it.

Your curves must
* enforce speed <= v_safe whenever d <= d_safe (the graders measure the actual
  tip speed from your log, so leave yourself some margin),
* be followable by the robot: slowing down from speed v to v_safe takes
  distance (v^2 - v_safe^2) / (2 a), and a is limited by the 25 mm/s^2 joint
  acceleration limit -- this may force a top speed inside the tube below 25 mm/s,
* not make the tool stall (if the gain reaches 0 the tool can never move again).

Figure 2 in the handout shows piecewise-linear examples; you may use curves.
Explain and justify your choices in the notebook (this is graded).

The tube curve uses its radius. The other curves use each structure's
safe-speed threshold and distance.
"""

from math import expm1, inf, sqrt

from src.simulation.constants import DT, PHI_MAX, R_TUBE, V_FREE

FREE_SPACE_SPEED_MM_S = V_FREE
TUBE_SPEED_MM_S = 5.0
SAFETY_SPEED_MULTIPLIER = 0.8
BRAKING_ACCEL_MM_S2 = 5.0


def _gain_at_force_limit(speed, phi_max):
    if not 0.0 < phi_max < inf:
        raise ValueError("phi_max must be positive and finite")
    return speed / phi_max


def kappa_free_space(phi_max: float = PHI_MAX) -> float:
    """kappa_A in free space, mm / (s N), so that kappa_A phi_max ~= V_FREE."""
    return _gain_at_force_limit(FREE_SPACE_SPEED_MM_S, phi_max)


def speed_limit(structure, d: float) -> float:
    """
    input:  structure -- a src.simulation.anatomy.Structure; d -- distance D_S of the tip from it (mm)
    output: v_S(d), the desired tip speed cap (mm/s) at that distance
    """
    if structure.type == "A":
        # The allowed interior has wall distance at most the tube radius.
        slow_distance = getattr(structure, "r_tube", R_TUBE)
        slow_speed = TUBE_SPEED_MM_S
    elif structure.v_safe == inf:
        return FREE_SPACE_SPEED_MM_S
    else:
        slow_distance = structure.d_safe
        slow_speed = SAFETY_SPEED_MULTIPLIER * structure.v_safe

    # Reserve one period of travel before the slow region. The speed curve
    # can begin braking beyond d_range, the range of the hard SDF fixture.
    sample_travel = FREE_SPACE_SPEED_MM_S * DT
    braking_distance = max(d - slow_distance - sample_travel, 0.0)
    transition_width = 0.75
    braking_distance += transition_width * expm1(-braking_distance / transition_width)
    braking_speed = sqrt(slow_speed**2 + 2.0 * BRAKING_ACCEL_MM_S2 * braking_distance)
    return min(FREE_SPACE_SPEED_MM_S, braking_speed)


def kappa_structure(structure, d: float, phi_max: float = PHI_MAX) -> float:
    """kappa_S(d) = v_S(d) / phi_max"""
    return _gain_at_force_limit(speed_limit(structure, d), phi_max)


def kappa_combined(structures, distances, phi_max: float = PHI_MAX) -> float:
    """
    input:  structures -- list of Structure; distances -- matching list of D_S values
    output: the minimum gain across all structures, or free-space gain
            when the scene is empty
    """
    if len(structures) != len(distances):
        raise ValueError("structures and distances must have matching lengths")
    speed = min(
        (speed_limit(structure, d) for structure, d in zip(structures, distances)),
        default=FREE_SPACE_SPEED_MM_S,
    )
    return _gain_at_force_limit(speed, phi_max)
