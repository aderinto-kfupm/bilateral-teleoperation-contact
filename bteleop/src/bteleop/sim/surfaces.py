"""Inspection surfaces and their paths.

Each surface gives:
  build(cid)          create the PyBullet body (static, contact stiffness/friction set by the scene)
  closest(p)          closest surface point to p and the outward unit normal there (ground truth)
  signed_dist(p)      distance of p from the surface along the normal (>0 outside)
  n0                  nominal normal: the "fixed" normal of the controller and the tool direction (-n0)
  e1, e2              scene axes (right, up) the close-up cameras and plots are built on
  s1, s2, stick_frame the left stick's axes, aligned with the main camera: stick right = screen right, up = away/up on screen
  path                (N, 3) points on the surface, the line to follow (dense, ~1 mm apart)
  overview            main-camera (distance, yaw, pitch, target)

Surfaces: plate (top-down, straight line), slope (plate tilted 20 deg), cylinder (convex, line over the crown),
dome (spherical cap, circular path), wall (vertical board facing the robot, the letters "ACG" written sideways,
as in the paper's blackboard task).
"""
import numpy as np
import pybullet as p


def _densify(pts, step=0.001):
    pts = np.asarray(pts, float)
    keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-9]   # drop repeated points
    pts = pts[keep]
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return np.array(out)


def camera_axes(yaw_deg, pitch_deg):
    """(right, up, forward) of PyBullet's debug camera in world coordinates, from its yaw and pitch [deg]."""
    y, q = np.radians(yaw_deg), np.radians(pitch_deg)
    fh = np.array([-np.sin(y), np.cos(y), 0.0])                  # horizontal viewing direction
    right = np.array([np.cos(y), np.sin(y), 0.0])
    forward = np.array([np.cos(q) * fh[0], np.cos(q) * fh[1], np.sin(q)])
    up = np.array([-np.sin(q) * fh[0], -np.sin(q) * fh[1], np.cos(q)])
    return right, up, forward


def screen_axes(n0, right, up, forward):
    """The left stick's axes in world coordinates, aligned with what the operator SEES: stick right = screen right, stick up =
    up on the screen (so away from the viewer on a horizontal surface, up on a vertical one). Both lie in the tangent plane of
    the surface (normal n0) and are orthonormal, so s1 * vx + s2 * vy is a velocity along the surface."""
    n0 = np.asarray(n0, float)

    def proj(v, *against):
        v = np.asarray(v, float)
        v = v - (v @ n0) * n0
        for a in against:
            v = v - (v @ a) * a
        return v
    s1 = proj(right)
    if np.linalg.norm(s1) < 0.2:                                 # the plane is seen edge-on from the side
        s1 = proj(forward)
    s1 /= np.linalg.norm(s1)
    s2 = proj(up, s1)
    if np.linalg.norm(s2) < 0.2:                                 # the plane is seen edge-on from above: use the viewing direction
        s2 = proj(forward, s1)
    if np.linalg.norm(s2) < 1e-6:
        s2 = np.cross(n0, s1)
    return s1, s2 / np.linalg.norm(s2)


class Surface:
    name = "surface"
    rgba = [0.85, 0.85, 0.9, 1]

    def __init__(self, table_z):
        self.table_z = table_z

    def stick_frame(self, yaw_deg=None, pitch_deg=None):
        """(s1, s2): the left stick's right and up directions for a main camera at this yaw and pitch (default: the surface's own
        overview camera). e1/e2 remain the scene axes the close-up cameras and plots are built on."""
        _, yaw, pitch, _ = self.overview
        right, up, forward = camera_axes(yaw if yaw_deg is None else yaw_deg, pitch if pitch_deg is None else pitch_deg)
        return screen_axes(self.n0, right, up, forward)

    # arc length along the path, for progress and coverage
    @property
    def tool_dir(self):
        """Direction the probe axis points (default: straight into the surface, -n0)."""
        return getattr(self, "_tool_dir", -self.n0)

    def finalize(self):
        seg = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        self.s_path = np.r_[0.0, np.cumsum(seg)]
        self.length = float(self.s_path[-1])
        d = np.diff(self.path, axis=0)                            # forward difference (strokes may retrace)
        tang = np.vstack([d, d[-1:]])
        self.tangent = tang / np.linalg.norm(tang, axis=1, keepdims=True)
        self.s1, self.s2 = self.stick_frame()

    def signed_dist(self, q):
        c, n = self.closest(q)
        return float(n @ (np.asarray(q) - c))


class Plate(Surface):
    name = "plate"
    rgba = [0.88, 0.91, 0.95, 1]       # painted aircraft skin

    def __init__(self, table_z):
        super().__init__(table_z)
        self.top = table_z + 0.12
        self.n0 = np.array([0.0, 0.0, 1.0])
        self.e1, self.e2 = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
        self.path = _densify([[0.45, 0, self.top], [0.65, 0, self.top]])
        self.overview = (0.65, 30, -25, [0.55, 0, self.top])
        self.finalize()

    def build(self, c):
        half = [0.25, 0.20, 0.05]
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half, **c)
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=self.rgba, **c)
        return p.createMultiBody(0, col, vis, [0.55, 0, self.top - half[2]], **c)

    def closest(self, q):
        return np.array([q[0], q[1], self.top]), self.n0.copy()


class Slope(Surface):
    """Flat board tilted by `angle` about y, rising towards +x."""
    name = "slope"

    def __init__(self, table_z, angle_deg=20.0):
        super().__init__(table_z)
        a = np.radians(angle_deg)
        self.c = np.array([0.55, 0.0, table_z + 0.16])
        self.n0 = np.array([-np.sin(a), 0.0, np.cos(a)])
        self.t = np.array([np.cos(a), 0.0, np.sin(a)])
        self.e1, self.e2 = self.t.copy(), np.array([0, 1.0, 0])
        self.angle = a
        self.path = _densify([self.c - 0.10 * self.t, self.c + 0.10 * self.t])
        self.overview = (0.65, 30, -20, self.c.tolist())
        self.finalize()

    def build(self, c):
        half = [0.25, 0.20, 0.02]
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half, **c)
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=self.rgba, **c)
        orn = p.getQuaternionFromEuler([0, -self.angle, 0])
        return p.createMultiBody(0, col, vis, (self.c - half[2] * self.n0).tolist(), orn, **c)

    def closest(self, q):
        q = np.asarray(q, float)
        return q - self.n0 * (self.n0 @ (q - self.c)), self.n0.copy()


class Cylinder(Surface):
    """Convex cylinder, axis along y; the path runs over the crown along x."""
    name = "cylinder"
    rgba = [0.50, 0.55, 0.60, 1]       # steel pipe

    def __init__(self, table_z, R=0.30):
        super().__init__(table_z)
        self.top, self.R = table_z + 0.12, R
        self.cc = np.array([0.55, 0.0, self.top - R])
        self.n0 = np.array([0.0, 0.0, 1.0])
        self.e1, self.e2 = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
        xs = np.linspace(0.45, 0.65, 201)                      # same x span as the plate
        self.path = np.c_[xs, np.zeros_like(xs), self.cc[2] + np.sqrt(R * R - (xs - self.cc[0]) ** 2)]
        self.overview = (0.65, 30, -25, [0.55, 0, self.top])
        self.finalize()

    def build(self, c):
        orn = p.getQuaternionFromEuler([np.pi / 2, 0, 0])
        col = p.createCollisionShape(p.GEOM_CYLINDER, radius=self.R, height=0.40, **c)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=self.R, length=0.40, rgbaColor=self.rgba, **c)
        return p.createMultiBody(0, col, vis, self.cc.tolist(), orn, **c)

    def closest(self, q):
        d = np.asarray(q, float) - self.cc
        r = np.array([d[0], 0.0, d[2]])
        n = r / max(np.linalg.norm(r), 1e-9)
        return self.cc + np.array([0, d[1], 0]) + self.R * n, n


class Dome(Surface):
    """Spherical cap; the path is a circle around the top, so the normal turns all the way round."""
    name = "dome"
    rgba = [0.72, 0.74, 0.78, 1]       # stainless pressure-vessel end cap

    def __init__(self, table_z, R=0.20, rho=0.06):
        super().__init__(table_z)
        self.top, self.R = table_z + 0.14, R
        self.sc = np.array([0.55, 0.0, self.top - R])
        self.n0 = np.array([0.0, 0.0, 1.0])
        self.e1, self.e2 = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
        ang = np.linspace(np.pi, np.pi + 2 * np.pi, 400)        # start at -x, counter-clockwise seen from above
        ring = np.c_[self.sc[0] + rho * np.cos(ang), rho * np.sin(ang), np.full_like(ang, self.top)]
        self.path = np.array([self.closest(q)[0] for q in ring])
        self.overview = (0.55, 30, -40, [0.55, 0, self.top])
        self.finalize()

    def build(self, c):
        col = p.createCollisionShape(p.GEOM_SPHERE, radius=self.R, **c)
        vis = p.createVisualShape(p.GEOM_SPHERE, radius=self.R, rgbaColor=self.rgba, **c)
        return p.createMultiBody(0, col, vis, self.sc.tolist(), **c)

    def closest(self, q):
        d = np.asarray(q, float) - self.sc
        n = d / max(np.linalg.norm(d), 1e-9)
        return self.sc + self.R * n, n


def _letters_acg(h=0.06, w=0.045, gap=0.02):
    """'A', 'C', 'G' as one continuous stroke in the wall plane (u to the right, v up), letters joined on the
    surface along the baseline, like writing without lifting the chalk. Units: m."""
    A = [(0, 0), (w / 2, h), (w, 0), (0.75 * w, h / 2), (0.25 * w, h / 2), (0.75 * w, h / 2), (w, 0)]
    x0 = w + gap
    r = h / 2
    cC = (x0 + r, r)
    arc = lambda c, a0, a1: [(c[0] + r * np.cos(a), c[1] + r * np.sin(a))  # noqa: E731
                             for a in np.linspace(np.radians(a0), np.radians(a1), 40)]
    C = arc(cC, 50, 310)
    x1 = x0 + 2 * r + gap
    cG = (x1 + r, r)
    G = arc(cG, 50, 360) + [(cG[0] + r * 0.15, r)]
    pts = A + [(x0 + r + r * np.cos(np.radians(50)), 0.0)] + C + [(x1 + r + r * np.cos(np.radians(50)), 0.0)] + G
    pts = np.array(pts)
    pts[:, 0] -= pts[:, 0].max() / 2                               # centre the word
    return pts


class Wall(Surface):
    """Vertical board facing the robot (normal -x). The operator writes "ACG" across it, as on a blackboard.
    Seen from behind the robot, the stick's right is -y and up is +z; the probe points horizontally (+x)."""
    name = "wall"

    def __init__(self, table_z):
        super().__init__(table_z)
        self.xw = 0.60
        self.n0 = np.array([-1.0, 0.0, 0.0])
        self.e1, self.e2 = np.array([0, -1.0, 0]), np.array([0, 0, 1.0])
        # chalk-like: the tool points 60 deg down into the board. A horizontal tool puts the Panda wrist (joint 6)
        # at its limit at this distance; at 60 deg every joint keeps > 0.5 rad of margin. The sphere touches the
        # board the same way at any tilt, and the hand stays ~6 cm clear of it.
        a = np.radians(60)
        self._tool_dir = np.array([np.cos(a), 0.0, -np.sin(a)])
        zc = table_z + 0.30
        uv = _letters_acg()
        pts = [[self.xw, -u, zc - 0.03 + v] for u, v in uv]
        self.path = _densify(pts)
        self.overview = (0.55, -60, -15, [self.xw, 0, zc])
        self.finalize()

    def build(self, c):
        half = [0.02, 0.25, 0.25]
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half, **c)
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=[0.2, 0.3, 0.25, 1], **c)
        return p.createMultiBody(0, col, vis, [self.xw + half[0], 0, self.table_z + half[2]], **c)

    def closest(self, q):
        return np.array([self.xw, q[1], q[2]]), self.n0.copy()


SURFACES = {"plate": Plate, "slope": Slope, "cylinder": Cylinder, "dome": Dome, "wall": Wall}
