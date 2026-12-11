"""
YOUR CODE -- constraints and bias terms for the Step 3 optimization problem.

Every period the controller solves for the joint increment dq (6 unknowns):

    dq = argmin  sum_i w_i || A_i dq - b_i ||^2
         s.t.    G dq <= h          (e.g. virtual fixtures)
                 lb <= dq <= ub     (joint limits)

This module builds the G/h and lb/ub pieces and the centering bias. The
objective terms are put together in approach.py and cooperative.py.
"""

import numpy as np

JOINT_BOUND_MARGIN = 1e-8  # fraction of the feasible interval toward the smallest motion
CLEARANCE_CONSUMPTION = 0.05  # fraction per control sample
MINIMUM_CLEARANCE_MM = 0.25
STOPPER_BASE_CLEARANCE_MM = 0.05
CENTERING_STIFFNESS_N_PER_MM = 0.05
CENTERING_FORCE_CAP_N = 1.0


def _stoppable_increment(distance, acceleration_step):
    """Largest increment that leaves enough travel to brake on later samples."""
    distance = np.maximum(distance, 0.0)
    can_brake = acceleration_step > 0.0
    scaled_distance = np.divide(
        distance, acceleration_step, out=np.zeros_like(distance), where=can_brake
    )
    # Invert the sum x + (x - a) + ... over the positive increments,
    # choosing the segment using the triangular distances between segments.
    samples = np.floor(0.5 + np.sqrt(0.25 + 2.0 * scaled_distance))
    increment = distance / samples + 0.5 * acceleration_step * (samples - 1.0)
    return np.where(can_brake, increment, 0.0)


def joint_motion_bounds(q, qdot, limits, dt):
    """
    Box constraints on the joint increment for one period.

    input:  q, qdot -- current joint positions / velocities (from ReadState)
            limits  -- JointLimits(q_min, q_max, qd_max, qdd_max)
            dt      -- controller period (s)
    output: (lb, ub), each shape (6,), so that lb <= dq <= ub keeps
              q_min <= q + dq <= q_max,
              |dq / dt| <= qd_max,
              |dq / dt - qdot| <= qdd_max dt
    The step also leaves room to brake before the travel limits. A state with
    no feasible command raises RuntimeError.
    """
    if not 0.0 < dt < np.inf:
        raise ValueError("dt must be positive and finite")
    q = np.asarray(q, dtype=float).reshape(6)
    previous_step = np.asarray(qdot, dtype=float).reshape(6) * dt
    speed_step = limits.qd_max * dt
    acceleration_step = limits.qdd_max * dt * dt

    position_lb = limits.q_min - q
    position_ub = limits.q_max - q
    brake_lb = -_stoppable_increment(-position_lb, acceleration_step)
    brake_ub = _stoppable_increment(position_ub, acceleration_step)
    hard_lb = np.maximum.reduce((position_lb, -speed_step, brake_lb))
    hard_ub = np.minimum.reduce((position_ub, speed_step, brake_ub))

    lb = np.maximum(hard_lb, previous_step - acceleration_step)
    ub = np.minimum(hard_ub, previous_step + acceleration_step)
    position_scale = np.maximum(1.0, np.maximum(np.abs(limits.q_min), np.abs(limits.q_max)))
    roundoff = 16.0 * np.finfo(float).eps * position_scale
    infeasible = (hard_lb > hard_ub) | (lb > ub + roundoff)
    if np.any(infeasible):
        joints = np.flatnonzero(infeasible) + 1
        raise RuntimeError(f"joint_motion_bounds: no feasible increment for joints {joints.tolist()}")

    # If the windows miss only by roundoff, keep the travel and braking cap.
    closest_step = np.clip(previous_step, hard_lb, hard_ub)
    lb = np.minimum(lb, closest_step)
    ub = np.maximum(ub, closest_step)

    # Nudge toward zero or the strongest feasible braking command.
    anchor = np.clip(0.0, lb, ub)
    return lb + JOINT_BOUND_MARGIN * (anchor - lb), ub + JOINT_BOUND_MARGIN * (anchor - ub)


def structure_constraints(scene, p_R, J_p):
    """
    Linearized SDF virtual fixtures.

    input:  scene -- Scene (iterate scene.structures; each has distance_at(p_R),
                     gradient_at(p_R) in robot coordinates, d_range, type, ...)
            p_R   -- tool tip position, robot coordinates (3,)
            J_p   -- 3x6 matrix, tip displacement in robot coordinates per dq
    output: (G, h) with G of shape (m, 6) so that G dq <= h keeps the tip out of
            every structure within d_range. To first order
                D_S(p + dp) ~= D_S(p) + grad D_S . dp
            Each active row caps the predicted inward displacement. At or
            below the minimum clearance only nondecreasing distance is allowed.
            Return np.zeros((0, 6)), np.zeros(0) if no structure is in range.
    """
    J_p = np.asarray(J_p, dtype=float).reshape(3, 6)
    rows = []
    bounds = []
    for structure in scene.structures:
        distance = structure.distance_at(p_R)
        if distance <= structure.d_range:
            gradient = structure.gradient_at(p_R)
            rows.append(-gradient @ J_p)
            margin = STOPPER_BASE_CLEARANCE_MM if structure.type == "D" else MINIMUM_CLEARANCE_MM
            bounds.append(CLEARANCE_CONSUMPTION * max(distance - margin, 0.0))
    return np.asarray(rows, dtype=float).reshape(-1, 6), np.asarray(bounds, dtype=float)


def centering_bias(scene, p_R) -> np.ndarray:
    """
    input:  scene, p_R -- as above
    output: a bias "force" (N, robot coordinates, shape (3,)) that pulls the tip
            toward the tube's centerline (scene.to_tube(p_R) gives tube coordinates;
            the tube axis is the tube z axis). It is added to the hand force in
            the admittance law, so keep it well below phi_max or it will fight the user.
    """
    x, y, _ = scene.to_tube(p_R)
    bias_tube = -CENTERING_STIFFNESS_N_PER_MM * np.array([x, y, 0.0])
    magnitude = np.linalg.norm(bias_tube)
    if magnitude > CENTERING_FORCE_CAP_N:
        bias_tube *= CENTERING_FORCE_CAP_N / magnitude
    return scene.F_tube.R.matrix @ bias_tube
