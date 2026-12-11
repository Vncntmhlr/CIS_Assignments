"""Check the moving rim Jacobian at a constructed tilted simulator pose."""
import numpy as np

from src import simulation as sim
from src.student.jacobian import jacobian_RT
from src.student.shaft_rows import shaft_constraints
from src.tools.frames import make_frame, rot_exp
from src.student.virtual_fixtures import structure_constraints


def rim_radius(robot, scene, q):
    frame = robot.tool_pose(q)
    point = scene.to_tube(frame.p.vec.ravel())
    axis = scene.F_tube.R.matrix.T @ frame.R.matrix[:, 2]
    offset = -point[2] / axis[2]
    assert 0 < offset < 150.0
    return np.linalg.norm((point + offset * axis)[:2])


def main():
    robot, scene = sim.create_robot(), sim.build_scene()
    tilt, y, depth = -0.05, -2.0, 38.0
    rim_x = -np.sqrt(9.955**2 - y**2)
    tip_x = rim_x - depth * np.tan(tilt)
    target = make_frame(rot_exp([0, tilt, 0]), scene.from_tube([tip_x, y, -depth]))
    q = robot.tool_inv_kins(target, seed=robot.read_state().q)
    frame = robot.tool_pose(q)
    J = jacobian_RT(q, robot.F_WT)
    R = frame.R.matrix
    p = frame.p.vec.ravel()
    J_p = R @ J[3:]
    shaft_G, shaft_h = shaft_constraints(scene, p, R[:, 2], J_p, R @ J[:3], 0.05)
    assert shaft_G.shape == (1, 6)
    h = 1e-6
    numeric = np.array([(rim_radius(robot, scene, q + h*b) - rim_radius(robot, scene, q - h*b)) / (2*h)
                        for b in np.eye(6)])
    np.testing.assert_allclose(shaft_G[0], numeric, atol=1e-6, rtol=0)
    G, bounds = structure_constraints(scene, p, J_p)
    test_increment = np.array([-0.002, 0.0, 0.0, 0.0, 0.0, 0.0])
    wall_row = G[0] @ test_increment
    assert wall_row <= bounds[0] and np.any(shaft_G @ test_increment > shaft_h)
    print("Constructed geometry only. No dynamic trajectory was run.")
    print(f"Rim radius {rim_radius(robot, scene, q):.9g} mm")
    print(f"Max absolute shaft Jacobian entry difference {max(abs(shaft_G[0]-numeric)):.9g}")
    print(f"Outward test increment: tip-wall row {wall_row:.9g} <= {bounds[0]:.9g} mm; "
          f"shaft row {(shaft_G @ test_increment)[0]:.9g} > {shaft_h[0]:.9g} mm")


if __name__ == "__main__":
    main()
