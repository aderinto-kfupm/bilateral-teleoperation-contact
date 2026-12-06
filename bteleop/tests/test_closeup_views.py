"""Every close-up tile is built on the stick frame: stick right = right of the tile, stick up = forward / up the tile."""
import numpy as np
import pytest

from bteleop.experiment.trial import VIEWS, Overlay
from bteleop.sim.surfaces import SURFACES


def overlay(surface, frame):
    o = Overlay.__new__(Overlay)                              # no window needed: only the camera geometry is under test
    o.S = SURFACES[surface](0.625)
    o.cam_target = o.S.path[0] + o.S.n0 * 0.001
    o.cam_n = o.S.n0.copy()
    o.frame = frame
    return o


@pytest.mark.parametrize("surface", ["plate", "cylinder", "dome", "wall"])
def test_in_every_tile_stick_right_is_screen_right_and_stick_up_is_forward(surface):
    S = SURFACES[surface](0.625)
    o = overlay(surface, (S.s1, S.s2))                        # the live screen-aligned stick frame
    n, a, b = o._frame()
    for name in VIEWS:
        eye, up = o._eye_up(name)
        f = o.cam_target - eye
        f /= np.linalg.norm(f)
        right = np.cross(f, np.asarray(up) / np.linalg.norm(up))
        right /= np.linalg.norm(right)
        assert right @ a > 0.99, name                         # stick right -> right of the tile
        assert f @ b > 0.3, name                              # stick up -> into the tile (forward)


def test_a_turned_stick_frame_turns_the_tiles():
    o = overlay("plate", (np.array([0.0, 1.0, 0.0]), np.array([-1.0, 0.0, 0.0])))      # stick right = +y
    for name in VIEWS:
        eye, up = o._eye_up(name)
        f = o.cam_target - eye
        right = np.cross(f / np.linalg.norm(f), up)
        assert right @ np.array([0.0, 1.0, 0.0]) / np.linalg.norm(right) > 0.99
