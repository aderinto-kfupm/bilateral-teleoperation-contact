"""Operators that need no hardware: a scripted one, a reactive one, and the keyboard.

The scripted operator does what a careless human might: lowers the probe until it touches, then presses
R2 to a fixed travel (push) and slides along +x with hand tremor, ignoring the cues.
The reactive one does the same but eases off R2 as the haptic cue grows, after a reaction delay.
With wander > 0 the stick also drifts sideways (a slowly varying aiming error, as in our human dome trials),
which the pursuit only partly corrects: the case the guidance fixture (method Xguide) is for.
"""
import numpy as np

from .base import Device, OperatorInput


class Scripted(Device):
    name = "scripted"

    def __init__(self, cfg, push=1.0, reactive=False, seed=0, v_t=0.03, v_app=0.03, press_s=0.3, lookahead=0.015,
                 wander=0.0, wander_tau=1.0):
        self.cfg, self.push, self.reactive = cfg, push, reactive
        self.name = "reactive" if reactive else "scripted"
        self.rng = np.random.default_rng(seed)
        self.v_t, self.v_app, self.look = v_t, v_app, lookahead
        self.alpha = cfg.sim.dt / press_s          # R2 press time constant (finger + lag)
        self.cue_buf = [0.0] * 36                  # ~150 ms reaction delay at 240 Hz
        self.r2 = 0.0
        self.phase = "approach"
        self.obs, self.S = None, None
        self.wander, self.w_a = wander, cfg.sim.dt / wander_tau   # sideways drift [fraction of v_t], OU time const
        self.w = 0.0

    def bind(self, surface):
        """Give the operator the surface it sees: the path to follow and the stick axes."""
        self.S = surface

    def observe(self, obs):
        self.obs = obs

    def read(self):
        o, S = self.obs or {}, self.S
        cue = max(o.get("a_vib", 0.0), o.get("a_trig", 0.0))
        self.cue_buf.append(cue)
        cue_d = self.cue_buf.pop(0)
        if self.phase == "approach":
            if o.get("contact"):
                self.phase = "trace"
            else:
                return OperatorInput(vh=-self.v_app)
        target = self.push * (max(0.0, 1 - 2 * cue_d) if self.reactive else 1.0)
        self.r2 += self.alpha * (target - self.r2)
        # pure pursuit: aim at the path point `lookahead` ahead of the current progress, on the surface plane
        k, tip = o["k"], np.asarray(o["tip"])
        j = min(len(S.path) - 1, int(np.searchsorted(S.s_path, S.s_path[k] + self.look)))
        d = S.path[j] - S.closest(tip)[0]
        n = S.closest(tip)[1]
        d -= (d @ n) * n
        nd = np.linalg.norm(d)
        v = d / nd * self.v_t if nd > 1e-6 else np.zeros(3)
        v *= 1 + self.rng.normal(0, 0.13)          # hand tremor on the speed (~4 mm/s at 30 mm/s)
        if self.wander > 0 and nd > 1e-6:
            # Ornstein-Uhlenbeck sideways drift, stationary std = wander * v_t
            self.w += -self.w_a * self.w + np.sqrt(2 * self.w_a) * self.wander * self.rng.normal()
            v += self.w * self.v_t * np.cross(n, d / nd)
        return OperatorInput(vx=float(v @ S.e1), vy=float(v @ S.e2), push=self.r2,
                             end=S.s_path[k] >= S.length - 0.002)


class Keyboard(Device):
    """Fallback without a pad (GUI window must have focus): arrows = x/y, Page Up/Down = height,
    S/W = R2 travel +/-10 % per press, V = camera view, R = reset, Q = end. No haptic cue."""
    name = "keyboard"

    def __init__(self, cfg):
        import pybullet as p
        self.p, self.cfg, self.push = p, cfg, 0.0

    def read(self):
        p, k = self.p, self.p.getKeyboardEvents()

        def down(*keys):
            return any(k.get(key, 0) & p.KEY_IS_DOWN for key in keys)

        def hit(ch):
            return any(k.get(ord(x), 0) & p.KEY_WAS_TRIGGERED for x in (ch, ch.upper()))

        self.push = float(np.clip(self.push + 0.1 * (hit("s") - hit("w")), 0, 1))
        h = self.cfg.haptic
        return OperatorInput(vx=(down(p.B3G_RIGHT_ARROW) - down(p.B3G_LEFT_ARROW)) * h.v_max,
                             vy=(down(p.B3G_UP_ARROW) - down(p.B3G_DOWN_ARROW)) * h.v_max,
                             vh=(down(p.B3G_PAGE_UP) - down(p.B3G_PAGE_DOWN)) * h.v_height,
                             push=self.push, reset=hit("r"), end=hit("q"), view=hit("v"))
