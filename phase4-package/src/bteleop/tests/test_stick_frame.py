"""The left stick follows the screen: stick right = screen right, stick up = away from the viewer (up on a vertical surface)."""
import numpy as np
import pytest

from bteleop.config import Config
from bteleop.devices.base import Device, OperatorInput
from bteleop.experiment.trial import run_trial
from bteleop.sim.surfaces import SURFACES, camera_axes, screen_axes


@pytest.mark.parametrize("name", list(SURFACES))
def test_stick_axes_are_tangent_orthonormal_and_follow_the_overview_camera(name):
    S = SURFACES[name](0.625)
    right, up, _ = camera_axes(S.overview[1], S.overview[2])
    assert np.linalg.norm(S.s1) == pytest.approx(1) and np.linalg.norm(S.s2) == pytest.approx(1)
    assert S.s1 @ S.s2 == pytest.approx(0, abs=1e-9)
    assert S.s1 @ S.n0 == pytest.approx(0, abs=1e-9) and S.s2 @ S.n0 == pytest.approx(0, abs=1e-9)
    assert S.s1 @ right > 0.8                      # stick right goes (nearly exactly) to screen right ...
    assert abs(S.s2 @ right) < 1e-9                # ... stick up does not drift sideways on screen ...
    assert S.s2 @ up > 0.1                         # ... and goes up the screen (the slope's 'away' runs downhill, so it rises least)


def test_turning_the_camera_turns_the_stick():
    n = np.array([0.0, 0.0, 1.0])
    s1, s2 = screen_axes(n, *camera_axes(0, -30))          # camera looking along +y
    assert np.allclose(s1, [1, 0, 0]) and np.allclose(s2, [0, 1, 0])
    s1, s2 = screen_axes(n, *camera_axes(90, -30))         # camera turned to look along -x: right is +y, away is -x
    assert np.allclose(s1, [0, 1, 0]) and np.allclose(s2, [-1, 0, 0])


def test_a_camera_level_with_a_horizontal_surface_still_gives_a_forward_axis():
    s1, s2 = screen_axes(np.array([0.0, 0.0, 1.0]), *camera_axes(30, 0))      # plane seen edge-on: 'up' falls back to forward
    assert np.allclose(s2, [-np.sin(np.radians(30)), np.cos(np.radians(30)), 0])


class Pad(Device):
    """A human-type device that pushes the stick right for 1.2 s, then ends the trial."""
    name = "gamepad"

    def __init__(self):
        self.k = 0

    def read(self):
        self.k += 1
        return OperatorInput(vx=0.05 if self.k < 290 else 0.0, end=self.k > 330)


@pytest.mark.parametrize("surface,screen", [("plate", True), ("plate", False), ("wall", True)])
def test_pushing_the_stick_right_moves_the_probe_along_the_screen_axis(surface, screen):
    cfg = Config()
    cfg.sim.surface, cfg.haptic.screen_stick = surface, screen
    cfg.task.timeout_s = 20.0
    rows, _ = run_trial(cfg, "baseline", Pad(), verbose=False)
    tip = np.array([[r["tip_x"], r["tip_y"], r["tip_z"]] for r in rows])
    d = tip[285] - tip[0]
    d /= np.linalg.norm(d)
    S = SURFACES[surface](0.625)
    axis = S.s1 if screen else S.e1
    assert d @ axis > 0.95
