"""Control-law checks against an ideal spring wall (no PyBullet): the properties claimed in Phase 2."""
import numpy as np

from bteleop.config import Config
from bteleop.control.controller import Controller, Mode
from bteleop.devices.base import OperatorInput


def wall_run(mode, push, seconds=4.0, cfg=None):
    """Probe 5 mm above a wall at z = 0 (Ke = 5000 N/m); the robot tracks p_c exactly. The operator lowers
    the setpoint 6 mm (to 1 mm into the wall), then presses R2 to `push` over 0.3 s and holds it.
    Returns the final force, the max force and the last output."""
    cfg = cfg or Config()
    ctrl = Controller(cfg, mode, [0.0, 0.0, 0.005])
    p_c, f_max, out = np.array([0.0, 0.0, 0.005]), 0.0, None
    for k in range(int(seconds / cfg.sim.dt)):
        t = k * cfg.sim.dt
        f_e = np.array([0.0, 0.0, -cfg.ctrl.Ke * max(0.0, -p_c[2])])    # force on the wall (pressing = -z)
        u = OperatorInput(vh=-0.01 if t < 0.6 else 0.0, push=push * float(np.clip((t - 0.6) / 0.3, 0, 1)))
        out = ctrl.step(u, f_e, p_c)
        p_c = out["p_c"]
        f_max = max(f_max, out["fn"])
    return out["fn"], f_max, out


def test_admittance_force_follows_equivalent_stiffness():
    cfg = Config()
    fn, _, _ = wall_run(Mode(feedback="virtual"), push=0.5, cfg=cfg)
    depth = 0.001 + cfg.haptic.push_depth * 0.5             # reference 1 + 10 mm below the wall surface
    assert abs(fn - cfg.Keq * depth) < 0.05 * cfg.Keq * depth


def test_saturation_bounds_force_while_virtual_feedback_keeps_growing():
    cfg = Config()
    fn, fmax, out = wall_run(Mode(feedback="virtual", saturation=True), push=1.0, cfg=cfg)
    assert abs(fn - cfg.ctrl.f_th) < 0.5                    # steady state held at the threshold
    assert fmax < cfg.task.f_fail                           # transient overshoot (not bounded by the method)
    assert out["f_hn"] > 2 * cfg.ctrl.f_th                  # the operator still feels the push


def test_force_tracking_reaches_desired_force():
    cfg = Config()
    fn, _, _ = wall_run(Mode(feedback="virtual", force_track=True), push=0.0, seconds=8.0, cfg=cfg)
    assert abs(fn - cfg.ctrl.f_des) < 0.3


def test_no_cue_in_free_space_and_none_in_baseline():
    _, _, out = wall_run(Mode(feedback="virtual"), push=0.0, seconds=0.4)
    assert out["a_vib"] < 0.02 and out["a_trig"] < 0.02
    _, _, out = wall_run(Mode(admittance=False, feedback="none"), push=1.0)
    assert out["a_vib"] == 0 and out["a_trig"] == 0
