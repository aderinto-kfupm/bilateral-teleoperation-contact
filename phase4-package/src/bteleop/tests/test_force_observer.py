"""The joint-torque force estimate must match PyBullet's true contact force on different surfaces."""
import numpy as np
import pytest

from bteleop.config import Config
from bteleop.estimation.force_observer import MomentumObserver
from bteleop.sim.scene import Scene


@pytest.mark.parametrize("surface", ["plate", "cylinder", "wall"])
def test_estimate_matches_true_contact_force(surface):
    cfg = Config()
    cfg.sim.surface = surface
    sc = Scene(cfg)
    S, ob = sc.surf, MomentumObserver(sc, cfg.obs)
    dt, r = cfg.sim.dt, cfg.sim.probe_radius
    k0 = len(S.path) // 3
    c0, n0 = S.closest(S.path[k0])
    start = c0 + n0 * (r + 0.03)
    errs, t = [], 0.0
    while t < 7.0:
        if t < 1.5:
            pc = start
        elif t < 4.0:
            pc = start - n0 * min(0.033, 0.02 * (t - 1.5))          # press 3 mm into the surface
        else:
            k = min(len(S.path) - 1, k0 + int(20 * (t - 4) / dt / 240))  # slide along the path (~20 mm/s)
            c, n = S.closest(S.path[k])
            pc = c + n * (r - 0.003)
        sc.command_tip(pc)
        sc.step()
        t += dt
        fe = ob.update(*sc.joint_state())
        if abs(t - 1.5) < dt / 2:
            ob.tare()
        if t > 3.5:
            errs.append((t, np.linalg.norm(fe - sc.true_contact_force())))
    sc.close()
    e = np.array(errs)
    rms = np.sqrt(np.mean(e[:, 1] ** 2))
    # friction jumps (slide onset, letter corners) are tracked with the observer's ~17 ms lag: brief spikes
    p95 = np.percentile(e[:, 1], 95)
    assert rms < 0.4, f"RMS force error {rms:.2f} N"
    assert p95 < 0.5, f"95th-percentile force error {p95:.2f} N"
