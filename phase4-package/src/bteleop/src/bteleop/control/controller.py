"""The teleoperation control law of Pagliara et al., one step per call (Phase 2 Fig. 1 block numbers).

  [1] operator input -> p_raw        tangential velocity and height rate integrated into p_base;
                                     R2 travel sets the depth below it:  p_raw = p_base - n * d_max * push
  [2] moving average (Eq. 3)         p_h: the operator's unsaturated reference
  [3] reference saturation (10-11)   p_d: normal component held at s_bar once f_n >= f_th
  [4] admittance (Eqs. 5-7)          Md p~'' + KD p~' + KP p~ = f_e - f_d ,  p_c = p_d - p~
  [8] virtual feedback (Eq. 12)      f_h = Kh (p_h - p_c) + Dh p~'      (unsaturated error)
  [9] cue map (Eq. 16)               a_vib, a_trig from the feedback force of the scenario
  [G] guidance fixture (extension)   admittance-type virtual fixture on the stick velocity (shared control):
                                     v = t t^T v + c_perp (I - t t^T) v + k_g e_perp     (Abbott & Okamura)

Frames: everything is in the robot base frame and the tool orientation is fixed, so R = I in Eqs. (4)-(7).
f_e is the force the robot exerts on the surface; n points out of the surface, so pressing gives n.f_e < 0
and the normal force is f_n = max(0, -n.f_e).
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

from ..config import unit


@dataclass
class Mode:
    """Scenario switches."""
    admittance: bool = True
    saturation: bool = False
    feedback: str = "virtual"       # "none" | "measured" (paper A) | "virtual" (paper B, C)
    force_track: bool = False       # extension: regulate f_n to f_des, operator steers tangentially
    normal: str = "fixed"           # "fixed" (surface's nominal n0) | "est" (from force and motion) | "oracle" (true)
    guide: bool = False             # extension: guidance virtual fixture toward the path (shared control)


class Controller:
    def __init__(self, cfg, mode: Mode, p0, n0=(0.0, 0.0, 1.0)):
        self.c, self.h, self.m = cfg.ctrl, cfg.haptic, mode
        self.dt, self.thr = cfg.sim.dt, cfg.obs.contact_thr
        self.Keq = cfg.Keq
        p0 = np.asarray(p0, float)
        self.p_base, self.p_raw, self.p_h = p0.copy(), p0.copy(), p0.copy()
        self.hist = deque([p0.copy()], maxlen=self.c.ma_window)
        self.p_c = p0.copy()
        self.pt, self.pt_v = np.zeros(3), np.zeros(3)
        self.n0 = unit(n0)
        self.n_est = self.n0.copy()
        self.v_f = np.zeros(3)
        self.latched, self.s_bar = False, np.nan
        self.touched = False

    # ------------------------------------------------------------- normal
    def _normal(self, f_e, tip_vel, n_true):
        if self.m.normal == "oracle" and n_true is not None:
            return n_true
        if self.m.normal == "est":
            f_on_probe = -f_e
            if np.linalg.norm(f_on_probe) > self.thr:
                # reaction force minus its component along the sliding direction (friction): Nasiri & Wang
                self.v_f += 0.2 * (tip_vel - self.v_f)
                sp = np.linalg.norm(self.v_f)
                if sp > 2e-3:
                    vh = self.v_f / sp
                    f_on_probe = f_on_probe - (f_on_probe @ vh) * vh
                n_raw = unit(f_on_probe, self.n_est)
                if n_raw @ self.n_est > 0:
                    self.n_est = unit(0.98 * self.n_est + 0.02 * n_raw, self.n_est)
            return self.n_est
        return self.n0

    # --------------------------------------------------------------- step
    # -------------------------------------------------------------- guide
    def _guide(self, vt, n, path_ref):
        """Guidance virtual fixture (admittance type): keep the stick velocity along the path tangent t,
        scale the sideways part by c_perp, and add a pull k_g * e_perp back onto the path.
        c_perp = 1, k_g = 0 is free motion; c_perp = 0 is a hard fixture (motion only along t)."""
        g = self.c
        pt, t = (np.asarray(a, float) for a in path_ref)
        t = t - (t @ n) * n
        nt = np.linalg.norm(t)
        if nt < 1e-9:
            return vt
        t /= nt
        v_par = (vt @ t) * t
        e = pt - self.p_base
        e = e - (e @ n) * n - (e @ t) * t              # sideways deviation only, in the tangent plane
        return v_par + g.guide_c * (vt - v_par) + g.guide_k * e

    # --------------------------------------------------------------- step
    def step(self, u, f_e, tip, tip_vel=np.zeros(3), n_true=None, v_world=None, path_ref=None):
        """u: OperatorInput; f_e: (estimated) force on the surface [N]; tip: measured probe centre (FK);
        v_world: the stick's tangential velocity in world axes (default: stick x/y = world x/y);
        path_ref: (nearest path point, path tangent) for the guidance fixture.
        Returns a dict of signals."""
        c, m, dt = self.c, self.m, self.dt
        f_e = np.asarray(f_e, float)
        n = self._normal(f_e, np.asarray(tip_vel, float), n_true)
        fn = max(0.0, -float(n @ f_e))
        contact = fn > self.thr
        self.touched |= contact

        # [1] operator input -> p_raw (tangential motion projected on the surface plane)
        v = np.array([u.vx, u.vy, 0.0]) if v_world is None else np.asarray(v_world, float)
        vt = v - (n @ v) * n
        if m.guide and path_ref is not None:
            vt = self._guide(vt, n, path_ref)
        self.p_base = self.p_base + vt * dt
        if m.force_track and self.touched:
            # extension: an outer integral loop on the force error moves the normal reference
            self.p_base = self.p_base - n * c.k_force * (c.f_des - fn) * dt
            depth = 0.0
        else:
            self.p_base = self.p_base + n * u.vh * dt
            depth = self.h.push_depth * float(np.clip(u.push, 0, 1))
        self.p_raw = self.p_base - n * depth

        # [2] moving average, Eq. (3)
        self.hist.append(self.p_raw.copy())
        self.p_h = np.mean(self.hist, axis=0)

        # [3] reference saturation along n, Eqs. (10)-(11)
        s_h = float(n @ self.p_h)
        s_d = s_h
        if m.saturation:
            if not self.latched and fn >= c.f_th:
                self.latched = True
                # surface rest estimate. Paper: last compliant command p_c. Our joint servo lags p_c by
                # ~1 mm during fast motion, so we use the measured probe position (forward kinematics)
                s_e = float(n @ np.asarray(tip, float))
                if c.rest_correction:
                    s_e += fn / c.Ke                               # plus the penetration already present
                self.s_bar = s_e - c.f_th / self.Keq               # Eq. (11), pressing = -n
            if self.latched:
                s_d = max(s_h, self.s_bar)                         # never deeper than s_bar
                if fn < 0.5 * c.f_th and s_h >= self.s_bar:        # operator backed off: release
                    self.latched = False
        p_d = self.p_h + n * (s_d - s_h)

        # [4] admittance, Eqs. (5)-(7): f~ = f_d - f_e with f_d = -f_des n in force tracking, else 0
        if m.admittance:
            f_d = -c.f_des * n if (m.force_track and self.touched) else np.zeros(3)
            acc = (f_e - f_d - c.KD * self.pt_v - c.KP * self.pt) / c.Md
            self.pt_v = self.pt_v + acc * dt
            self.pt = self.pt + self.pt_v * dt
            self.p_c = p_d - self.pt
        else:
            self.pt, self.pt_v = np.zeros(3), np.zeros(3)
            self.p_c = p_d.copy()

        # [8] virtual feedback from the unsaturated error, Eq. (12)
        f_h = c.Kh * (self.p_h - self.p_c) + c.Dh * self.pt_v if m.admittance else np.zeros(3)
        f_hn = max(0.0, -float(n @ f_h))                          # pushing into the surface
        # [9] cue map, Eq. (16): the scenario's feedback force drives both channels
        fb = {"none": 0.0, "measured": fn, "virtual": f_hn}[m.feedback]
        a_vib = float(np.clip(fb / self.h.f_vib_max, 0, 1))
        a_trig = float(np.clip(fb / self.h.f_trig_max, 0, 1))
        return dict(n=n, fn=fn, contact=contact, p_raw=self.p_raw.copy(), p_h=self.p_h.copy(), p_d=p_d,
                    p_c=self.p_c.copy(), f_h=f_h, f_hn=f_hn, fb=fb, a_vib=a_vib, a_trig=a_trig,
                    saturated=self.latched, n_est=self.n_est.copy())
