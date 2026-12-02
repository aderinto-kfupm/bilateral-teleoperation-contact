"""Contact force from joint torques, as on a real Franka (no wrist force sensor).

Robot dynamics with a contact (Lecture 15):   M(q) q'' + C(q,q') q' + g(q) = tau_m + tau_ext,   tau_ext = J^T(q) W

Generalized-momentum observer (De Luca et al.): with p = M q' and M' = C + C^T,
    p' = tau_m + tau_ext + C^T q' - g
    r  = K_O ( p - p(0) - integral( tau_m + C^T q' - g + r ) dt )   =>   r' = K_O (tau_ext - r)
so r is a first-order low-pass estimate of tau_ext that needs no joint acceleration.
C^T q' is formed as M' q' - C q', with M' from a finite difference and C q' = n(q,q') - g(q) from
inverse dynamics. The wrench at the probe follows from W = (J^T)^+ r, and the force the robot
exerts on the surface is f_e = -f_W (W is the wrench the surface applies to the probe).

A tare over a still, free-space window removes the tool weight and constant model bias, as is done
with a real force/torque sensor or Franka's external-torque estimate.
"""
import os
from collections import deque

import numpy as np
import pybullet as p
import pybullet_data


class MomentumObserver:
    """mass_scale != 1 gives the observer a WRONG robot model (all link masses and inertias scaled), and
    noise > 0 adds Gaussian noise [N m] to the measured motor torques: the conditions of a real robot."""

    def __init__(self, scene, obs_cfg, mass_scale=1.0, noise=0.0, k_o=None, seed=0):
        self.s, self.cfg, self.dt = scene, obs_cfg, scene.dt
        self.k_o = obs_cfg.k_o if k_o is None else k_o
        self.noise, self.rng = noise, np.random.default_rng(seed)
        self.model, self.mcid = scene.robot, scene.cid
        if mass_scale != 1.0:
            self.mcid = p.connect(p.DIRECT)
            p.setGravity(0, 0, -9.81, physicsClientId=self.mcid)        # a new client starts with zero gravity
            self.model = p.loadURDF(os.path.join(pybullet_data.getDataPath(), "franka_panda/panda.urdf"),
                                    useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE, physicsClientId=self.mcid)
            for link in range(-1, p.getNumJoints(self.model, physicsClientId=self.mcid)):
                info = p.getDynamicsInfo(self.model, link, physicsClientId=self.mcid)
                p.changeDynamics(self.model, link, mass=info[0] * mass_scale,
                                 localInertiaDiagonal=[v * mass_scale for v in info[2]], physicsClientId=self.mcid)
        self.n = len(scene.movable)
        self.arm = [scene.movable.index(j) for j in range(7)]
        self.r = np.zeros(self.n)
        self.integral = None
        self.p0 = None
        self.M_prev = None
        self.bias = np.zeros(3)
        self._recent = deque(maxlen=max(1, int(obs_cfg.tare_s / self.dt)))
        self.f_e = np.zeros(3)

    # dynamics terms from PyBullet's model of the same URDF (the "robot model" a controller would hold)
    def _M(self, q):
        return np.array(p.calculateMassMatrix(self.model, q.tolist(), physicsClientId=self.mcid))

    def _id(self, q, dq):
        z = [0.0] * self.n
        return np.array(p.calculateInverseDynamics(self.model, q.tolist(), dq.tolist(), z,
                                                   physicsClientId=self.mcid))

    def _jacobian(self, q):
        z = [0.0] * self.n
        Jv, Jw = p.calculateJacobian(self.model, self.s.hand, self.s.tool_in_hand, q.tolist(), z, z,
                                     physicsClientId=self.mcid)
        return np.vstack([np.array(Jv), np.array(Jw)])          # 6 x n, at the probe centre

    def close(self):
        if self.mcid != self.s.cid:
            p.disconnect(self.mcid)

    def tare(self):
        """Zero the estimate on the last tare_s seconds. Call while the probe is still and in free space."""
        self.bias = np.mean(self._recent, axis=0)

    def update(self, q, dq, tau_m):
        """One observer step. Returns f_e, the force the robot exerts on the surface (world frame) [N]."""
        if self.noise > 0:
            tau_m = tau_m + self.rng.normal(0, self.noise, len(tau_m))
        M = self._M(q)
        g = self._id(q, np.zeros_like(dq))
        Cdq = self._id(q, dq) - g
        Mdot = np.zeros_like(M) if self.M_prev is None else (M - self.M_prev) / self.dt
        self.M_prev = M
        CTdq = Mdot @ dq - Cdq
        mom = M @ dq
        if self.p0 is None:
            self.p0, self.integral = mom.copy(), np.zeros(self.n)
        self.integral += (tau_m + CTdq - g + self.r) * self.dt
        self.r = self.k_o * (mom - self.p0 - self.integral)

        J = self._jacobian(q)[:, self.arm]                      # arm joints only
        W = np.linalg.pinv(J.T, rcond=1e-3) @ self.r[self.arm]  # wrench on the probe from the surface
        f = -W[:3]
        self._recent.append(f)
        self.f_e = f - self.bias
        return self.f_e
