"""The scenery (sim/decor.py) is visual only: no collision shapes, so no result can change."""
import pybullet as p
import pytest

from bteleop.config import Config
from bteleop.devices.operators import Scripted
from bteleop.experiment.metrics import metrics
from bteleop.experiment.trial import run_trial
from bteleop.sim.scene import Scene
from bteleop.sim.surfaces import SURFACES


@pytest.mark.parametrize("surface", list(SURFACES))
def test_every_surface_gets_scenery_without_collision_shapes(surface):
    cfg = Config()
    cfg.sim.surface = surface
    sc = Scene(cfg)
    try:
        assert len(sc.decor_ids) >= 2                                        # at least the START and FINISH markers
        for body in sc.decor_ids:
            assert p.getCollisionShapeData(body, -1, physicsClientId=sc.cid) == ()
    finally:
        sc.close()


def test_scenery_can_be_switched_off():
    cfg = Config()
    cfg.sim.scenery = False
    sc = Scene(cfg)
    try:
        assert sc.decor_ids == []
    finally:
        sc.close()


@pytest.mark.parametrize("surface,method", [("plate", "C"), ("cylinder", "X")])
def test_results_are_identical_with_and_without_scenery(surface, method):
    out = []
    for scenery in (True, False):
        cfg = Config()
        cfg.sim.surface, cfg.sim.scenery = surface, scenery
        cfg.task.timeout_s = 30.0
        rows, info = run_trial(cfg, method, Scripted(cfg, push=1.0, seed=0), verbose=False)
        m = metrics(rows, cfg, info)
        out.append((m["fn_peak"], m["fn_mean"], m["success"], m["time_s"]))
    assert out[0] == out[1]
