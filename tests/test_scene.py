"""Geometry check of the sinusoidal heightfield (needs PyBullet). Run: python tests/test_scene.py"""
import numpy as np
import pybullet as p
from teleop.scene import Scene


def test_wavy_heightfield_matches_analytic_height_and_is_constant_in_y():
    sc = Scene(surface="wavy")
    try:
        for x in (0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70):
            for y in (-0.1, 0.0, 0.1):
                hit = p.rayTest([x, y, sc.surface_top + 0.05], [x, y, sc.surface_top - 0.05])[0]
                assert hit[0] == sc.surface, (x, y)
                want = sc.surface_height_normal(x)[0]
                assert abs(hit[3][2] - want) < 1e-3, (x, y, hit[3][2], want)
        assert abs(np.linalg.norm(sc.surface_height_normal(0.5)[1]) - 1) < 1e-9
    finally:
        sc.close()


if __name__ == "__main__":
    test_wavy_heightfield_matches_analytic_height_and_is_constant_in_y()
    print("ok   test_wavy_heightfield_matches_analytic_height_and_is_constant_in_y")
