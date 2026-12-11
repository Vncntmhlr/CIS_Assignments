"""Verify the guarded bias using the isolated selected implementation."""
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np

from src import simulation as sim
from src.simulation import constants as C
from src.student.cooperative import desired_tip_motion
from src.student.intent_bias import guarded_spring
from src.student.virtual_fixtures import centering_bias
from src.tools.frames import make_frame, rot_exp


def main():
    guarded_samples = 0
    larger_samples = 0
    max_axial_bias = 0.0
    max_tangent_bias = 0.0
    for tilt in ([0.0, 0.0, 0.0], [0.18, -0.11, 0.24]):
        rotation = rot_exp(tilt)
        scene = sim.build_scene(F_tube=make_frame(rotation, C.F_TUBE.p.vec))
        for radius, depth, azimuth, outward, tangential, axial in product(
            (0.0, 2.0, 6.5, 9.75), (-1.0, 20.0, 78.0),
            (0.25, 2.8), (-2.0, 0.0, 0.5, 1.6, 2.4), (-0.5, 0.75), (-4.2, 0.0, 1.0),
        ):
            lateral = np.array([np.cos(azimuth), np.sin(azimuth), 0.0])
            tangent = np.array([-np.sin(azimuth), np.cos(azimuth), 0.0])
            axis = rotation[:, 2]
            er, et = rotation @ lateral, rotation @ tangent
            point = scene.from_tube(radius*lateral + [0.0, 0.0, -depth])
            hand = outward*er + tangential*et + axial*axis
            spring = centering_bias(scene, point)
            bias = guarded_spring(scene, point, hand, spring, 1.0)
            if np.linalg.norm(bias) > np.linalg.norm(spring) + 1e-12:
                larger_samples += 1
                assert radius > 0.0 and depth > 0.0 and outward > 0.0
                assert axial < 0.0
                assert (hand+bias) @ er >= -1e-12
                assert np.linalg.norm(bias) <= 2.4 + 1e-12
            max_axial_bias = max(max_axial_bias, abs(float(bias @ axis)))
            max_tangent_bias = max(max_tangent_bias, abs(float(bias @ et)))
            dp = desired_tip_motion(hand, point, scene, C.DT)
            if axial == 0.0:
                assert abs(dp @ axis) < 1e-12
            else:
                assert axial * (dp @ axis) > 0.0
            guarded_samples += 1
    assert max(max_axial_bias, max_tangent_bias) < 1e-12
    Path(sys.argv[1]).write_text(json.dumps({
        "samples": guarded_samples, "stronger_bias_samples": larger_samples,
        "max_axial_bias_N": max_axial_bias, "max_tangential_bias_N": max_tangent_bias,
        "desired_axial_displacement_preserved_sign": True,
    }, indent=2) + "\n")


if __name__ == "__main__":
    main()
