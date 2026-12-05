"""PyBullet world: Franka Panda on a table, spherical probe on the flange, one inspection surface.

The robot is joint-position controlled (like the paper's UR10); the probe position is commanded through
damped-least-squares IK. What the controller may use is what a real Franka provides: joint positions,
velocities and motor torques. The true contact force (from PyBullet's contact points) is kept only as
ground truth for scoring the force estimate.
"""
import os

import numpy as np
import pybullet as p
import pybullet_data

from .surfaces import SURFACES

ARM = list(range(7))
TAU_MAX = [87, 87, 87, 87, 12, 12, 12]


class Scene:
    def __init__(self, cfg, gui=False):
        self.cfg, s = cfg, cfg.sim
        self.dt = s.dt
        self.cid = p.connect(p.GUI if gui else p.DIRECT)
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=self.cid)
            p.configureDebugVisualizer(p.COV_ENABLE_KEYBOARD_SHORTCUTS, 0, physicsClientId=self.cid)
        c = dict(physicsClientId=self.cid)
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), **c)
        p.setTimeStep(s.dt, **c)
        p.setGravity(0, 0, -9.81, **c)
        p.setPhysicsEngineParameter(numSolverIterations=s.solver_iterations, **c)
        p.loadURDF("plane.urdf", **c)
        table = p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True, **c)
        self.table_z = p.getAABB(table, **c)[1][2]
        self.robot = p.loadURDF(os.path.join(pybullet_data.getDataPath(), "franka_panda/panda.urdf"),
                                [0, 0, self.table_z], useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE, **c)
        self.movable = [j for j in range(p.getNumJoints(self.robot, **c))
                        if p.getJointInfo(self.robot, j, **c)[2] != p.JOINT_FIXED]
        self.hand = next(j for j in range(p.getNumJoints(self.robot, **c))
                         if p.getJointInfo(self.robot, j, **c)[12] == b"panda_hand")
        self.lo = np.array([p.getJointInfo(self.robot, j, **c)[8] for j in ARM])
        self.hi = np.array([p.getJointInfo(self.robot, j, **c)[9] for j in ARM])
        # no hidden damping: the observer's model must match the simulated dynamics
        for link in range(-1, p.getNumJoints(self.robot, **c)):
            p.changeDynamics(self.robot, link, linearDamping=0, angularDamping=0, jointDamping=0, **c)
        self.surf = SURFACES[s.surface](self.table_z)
        for j, q in zip(ARM, s.q_home):
            p.resetJointState(self.robot, j, q, **c)
        self._build_surface()
        self._build_probe()
        # tool orientation: the probe axis (hand z) points into the surface (surf.tool_dir, normally -n0)
        R_home = np.array(p.getMatrixFromQuaternion(p.getLinkState(self.robot, self.hand, **c)[5])).reshape(3, 3)
        self.hand_R = _rot_between(R_home[:, 2], self.surf.tool_dir) @ R_home
        self.hand_orn = _quat(self.hand_R)
        self.q_rest = self._solve_rest()                                # start and null-space posture
        for j, q in zip(ARM, self.q_rest):
            p.resetJointState(self.robot, j, q, **c)
        self.q_cmd = np.array(self.q_rest, float)
        for _ in range(120):
            self._drive(self.q_cmd)
            p.stepSimulation(**c)

    # ------------------------------------------------------------------ build
    def _build_surface(self):
        s, c = self.cfg.sim, dict(physicsClientId=self.cid)
        self.surface = self.surf.build(c)
        self.virtual = bool(getattr(self.surf, "virtual_contact", False))
        self._f_virtual = np.zeros(3)
        self.d_virtual = 2 * np.sqrt(s.surface_stiffness / 2 * s.probe_mass)  # as Bullet's contact damping
        p.changeDynamics(self.surface, -1, lateralFriction=s.friction, contactStiffness=s.surface_stiffness,
                         contactDamping=2 * np.sqrt(s.surface_stiffness * 0.05), **c)

    def _build_probe(self):
        s, c = self.cfg.sim, dict(physicsClientId=self.cid)
        col = p.createCollisionShape(p.GEOM_SPHERE, radius=s.probe_radius, **c)
        vis = p.createVisualShape(p.GEOM_SPHERE, radius=s.probe_radius, rgbaColor=[0.9, 0.1, 0.1, 1], **c)
        hs = p.getLinkState(self.robot, self.hand, **c)
        pos, orn = p.multiplyTransforms(hs[4], hs[5], [0, 0, s.tool_offset], [0, 0, 0, 1])
        self.probe = p.createMultiBody(s.probe_mass, col, vis, pos, orn, **c)
        com = np.array(p.getLinkState(self.robot, self.hand, **c)[2])       # hand COM offset in link frame
        self.tool_in_hand = (np.array([0, 0, s.tool_offset]) - com).tolist()
        p.createConstraint(self.robot, self.hand, self.probe, -1, p.JOINT_FIXED, [0, 0, 0],
                           self.tool_in_hand, [0, 0, 0], **c)
        for link in range(-1, p.getNumJoints(self.robot, **c)):              # probe touches only the surface
            p.setCollisionFilterPair(self.robot, self.probe, link, -1, 0, **c)
        # PyBullet multiplies the two bodies' friction coefficients: 1.0 here keeps mu = s.friction
        p.changeDynamics(self.probe, -1, lateralFriction=1.0, contactStiffness=s.surface_stiffness,
                         contactDamping=2 * np.sqrt(s.surface_stiffness * 0.05),
                         linearDamping=0, angularDamping=0, **c)

    # ------------------------------------------------------------- geometry
    def surface_point(self, q):
        """Ground truth: closest surface point to q and the outward normal there."""
        return self.surf.closest(q)

    def gap(self, tip):
        """Signed distance from the probe surface to the inspected surface (<0 = penetration)."""
        return self.surf.signed_dist(tip) - self.cfg.sim.probe_radius

    # ---------------------------------------------------------------- state
    def joint_state(self):
        """What a real Franka provides: q, dq and the motor torques of all movable joints."""
        st = p.getJointStates(self.robot, self.movable, physicsClientId=self.cid)
        return (np.array([x[0] for x in st]), np.array([x[1] for x in st]), np.array([x[3] for x in st]))

    def tip(self):
        pos, orn = p.getBasePositionAndOrientation(self.probe, physicsClientId=self.cid)
        vel = p.getBaseVelocity(self.probe, physicsClientId=self.cid)[0]
        return np.array(pos), np.array(vel)

    def true_contact_force(self):
        """Ground truth: force the probe exerts on the surface [N] (PyBullet contact points)."""
        if self.virtual:
            return self._f_virtual.copy()
        f_on_probe = np.zeros(3)
        for c in p.getContactPoints(self.probe, self.surface, physicsClientId=self.cid):
            nB = np.array(c[7])                                      # surface -> probe
            # lateral friction is reported as acting on body B (the surface): flip it for the probe
            f_on_probe += c[9] * nB - c[10] * np.array(c[11]) - c[12] * np.array(c[13])
        return -f_on_probe

    # -------------------------------------------------------------- command
    def _drive(self, q):
        p.setJointMotorControlArray(self.robot, ARM, p.POSITION_CONTROL, targetPositions=list(q),
                                    positionGains=[self.cfg.sim.servo_gain] * 7, forces=TAU_MAX,
                                    physicsClientId=self.cid)
        p.setJointMotorControlArray(self.robot, [9, 10], p.POSITION_CONTROL, targetPositions=[0.0, 0.0],
                                    forces=[20, 20], physicsClientId=self.cid)

    def command_tip(self, p_c, iters=2, lam=0.02, k_null=0.05, max_step=0.1, drive=True):
        """Differential IK for the probe centre p_c and the fixed tool orientation, then joint position control.

        Damped least squares with a null-space posture task (redundancy resolution, 7 joints for a 6-D task):
            dq = J^T (J J^T + lam^2 I)^-1 e  +  (I - J^+ J) k_null (q_rest - q)
        e = [position error of the probe centre; orientation error], J = 6x7 geometric Jacobian at the probe
        centre, linearized at the current joint command. Returns the smallest joint-limit margin [rad]."""
        c = dict(physicsClientId=self.cid)
        q = self.q_cmd.copy()
        q_rest = np.array(self.q_rest)
        z = [0.0] * len(self.movable)
        for _ in range(iters):
            x, R = self._fk_tool(q)
            e_p = np.asarray(p_c) - x
            # rotation error on SO(3) (Lecture 18, notes Eq. 4.8): e_R = (log R_d^e)^v with R_d^e = (R_e^0)^T R_d^0,
            # expressed in {e}; rotated to the base frame because PyBullet's Jacobian is in the base frame
            e_o = R @ so3_log(R.T @ self.hand_R)
            qf = list(q) + [0.0] * (len(self.movable) - 7)
            Jv, Jw = p.calculateJacobian(self.robot, self.hand, self.tool_in_hand, qf, z, z, **c)
            J = np.vstack([np.array(Jv)[:, :7], np.array(Jw)[:, :7]])
            JJt = J @ J.T + lam ** 2 * np.eye(6)
            J_pinv = J.T @ np.linalg.inv(JJt)
            dq = J_pinv @ np.r_[e_p, e_o] + (np.eye(7) - J_pinv @ J) @ (k_null * (q_rest - q))
            n = np.linalg.norm(dq)
            if n > max_step:
                dq *= max_step / n
            q = np.clip(q + dq, self.lo, self.hi)
        self.q_cmd = q
        if drive:
            self._drive(self.q_cmd)
        return float(np.min(np.minimum(self.q_cmd - self.lo, self.hi - self.q_cmd)))

    def _solve_rest(self, iters=400):
        """Kinematic IK (no physics) from the home pose to 1 cm off the path centre with the tool orientation:
        a comfortable posture near the task, used as the start pose and the null-space target."""
        S, r = self.surf, self.cfg.sim.probe_radius
        mid = S.path[len(S.path) // 2] if S.name == "dome" else S.path.mean(axis=0)
        c0, n0 = S.closest(mid)
        target = c0 + n0 * (r + 0.01)
        self.q_rest = tuple(self.cfg.sim.q_home)
        self.q_cmd = np.array(self.q_rest, float)
        for _ in range(iters):
            self.command_tip(target, iters=1, k_null=0.02, drive=False)
        return tuple(self.q_cmd)

    def _fk_tool(self, q):
        """Forward kinematics of the probe centre and the hand rotation at joint vector q (state is restored)."""
        c = dict(physicsClientId=self.cid)
        saved = [p.getJointState(self.robot, j, **c)[:2] for j in ARM]
        for j, qj in zip(ARM, q):
            p.resetJointState(self.robot, j, qj, **c)
        ls = p.getLinkState(self.robot, self.hand, computeForwardKinematics=True, **c)
        for j, (qj, dqj) in zip(ARM, saved):
            p.resetJointState(self.robot, j, qj, dqj, **c)
        R = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
        return np.array(ls[4]) + R @ np.array([0, 0, self.cfg.sim.tool_offset]), R

    def _hand_target(self, p_c):
        return (np.asarray(p_c) - self.hand_R @ np.array([0, 0, self.cfg.sim.tool_offset])).tolist()

    def _virtual_contact(self):
        """Analytic contact for surfaces without a reliable Bullet collision shape (sshape): the environment
        model of the paper, a spring K_e along the exact normal with a little damping, plus Coulomb friction
        (regularised below 1 mm/s), applied to the probe as an external force for the next physics step."""
        s, c = self.cfg.sim, dict(physicsClientId=self.cid)
        pos = np.array(p.getBasePositionAndOrientation(self.probe, **c)[0])
        vel = np.array(p.getBaseVelocity(self.probe, **c)[0])
        cp, n = self.surf.closest(pos)
        depth = s.probe_radius - float(n @ (pos - cp))
        f = np.zeros(3)
        if depth > 0:
            Ke = s.surface_stiffness / 2                                   # two springs in series, as for Bullet
            fn = max(0.0, Ke * depth - self.d_virtual * float(n @ vel))
            vt = vel - (n @ vel) * n
            f = fn * n - s.friction * fn * vt / max(np.linalg.norm(vt), 1e-3)
            p.applyExternalForce(self.probe, -1, f.tolist(), (pos - s.probe_radius * n).tolist(), p.WORLD_FRAME, **c)
        self._f_virtual = -f                                               # force on the surface

    def step(self):
        if self.virtual:
            self._virtual_contact()
        p.stepSimulation(physicsClientId=self.cid)

    def close(self):
        p.disconnect(self.cid)


def so3_log(R):
    """(log R)^v on SO(3): axis times angle, from cos(phi) = (tr R - 1)/2 and log R = phi/(2 sin phi) (R - R^T)."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    phi = float(np.arccos(c))
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if phi < 1e-6:
        return 0.5 * w                                     # first order near the identity
    if np.pi - phi < 1e-4:                                 # phi = pi: axis from the symmetric part
        k = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0))
        k *= np.sign(w + 1e-12)
        return phi * k / np.linalg.norm(k)
    return phi / (2 * np.sin(phi)) * w


def _rot_between(a, b):
    """Rotation matrix turning unit vector a onto unit vector b (Rodrigues)."""
    a, b = np.asarray(a, float) / np.linalg.norm(a), np.asarray(b, float) / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3)
        k = np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0])
        k /= np.linalg.norm(k)
        return 2 * np.outer(k, k) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 - c) / (np.linalg.norm(v) ** 2)


def _quat(R):
    """Rotation matrix -> PyBullet quaternion (x, y, z, w)."""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = np.copysign(x, R[2, 1] - R[1, 2])
    y = np.copysign(y, R[0, 2] - R[2, 0])
    z = np.copysign(z, R[1, 0] - R[0, 1])
    return [x, y, z, w]
