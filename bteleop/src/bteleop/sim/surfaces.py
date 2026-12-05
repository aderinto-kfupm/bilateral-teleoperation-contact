"""Inspection surfaces and their paths.

Each surface gives:
  build(cid)          create the PyBullet body (static, contact stiffness/friction set by the scene)
  closest(p)          closest surface point to p and the outward unit normal there (ground truth)
  signed_dist(p)      distance of p from the surface along the normal (>0 outside)
  n0                  nominal normal: the "fixed" normal of the controller and the tool direction (-n0)
  e1, e2              world directions of the left stick (right, up) as the operator sees the surface
  path                (N, 3) points on the surface, the line to follow (dense, ~1 mm apart)
  overview            main-camera (distance, yaw, pitch, target)

Surfaces: plate (top-down, straight line), slope (plate tilted 20 deg), cylinder (convex, line over the crown),
dome (spherical cap, circular path), sshape (S-shaped profile: a convex crest then a concave trough, so the
normal tilts both ways and the surface first rises then falls away), wall (vertical board facing the robot, the
letters "ACG" written sideways, as in the paper's blackboard task).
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


class Surface:
    name = "surface"
    rgba = [0.85, 0.85, 0.9, 1]

    def __init__(self, table_z):
        self.table_z = table_z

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

    def signed_dist(self, q):
        c, n = self.closest(q)
        return float(n @ (np.asarray(q) - c))


class Plate(Surface):
    name = "plate"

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


class SShape(Surface):
    """S-shaped profile along x, extruded along y:  z(x) = z0 + A sin(k (x - x0)),  k = 2 pi / lambda.
    Over the path (one wavelength) the probe climbs a convex crest, then drops into a concave trough:
    the normal tilts +-atan(A k) = +-32 deg and the curvature changes sign (smallest radius 1/(A k^2) = 5 cm,
    larger than the 1 cm probe, so the sphere touches at one point everywhere).

    Contact is ANALYTIC (virtual_contact): Bullet's sphere-on-triangle-mesh contact chatters by +-2 N even on a
    flat mesh, and tiled boxes catch at their seams. The scene instead applies the paper's environment model
    to the probe every step: a spring-damper along the exact normal plus Coulomb friction (scene._virtual_contact).
    The mesh is visual only."""
    name = "sshape"
    virtual_contact = True

    def __init__(self, table_z, A=0.02, lam=0.20):
        super().__init__(table_z)
        self.z0, self.A, self.k, self.x0 = table_z + 0.12, A, 2 * np.pi / lam, 0.45
        self.n0 = np.array([0.0, 0.0, 1.0])
        self.e1, self.e2 = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
        xs = np.linspace(self.x0, self.x0 + lam, 1001)
        self.path = np.c_[xs, np.zeros_like(xs), self.f(xs)]
        self.overview = (0.65, 0, -20, [0.55, 0, self.z0])
        self.finalize()

    def f(self, x):
        return self.z0 + self.A * np.sin(self.k * (x - self.x0))

    def df(self, x):
        return self.A * self.k * np.cos(self.k * (x - self.x0))

    def d2f(self, x):
        return -self.A * self.k ** 2 * np.sin(self.k * (x - self.x0))

    def build(self, c):
        """Visual-only slab: the S profile on top (2 mm along x), x 0.35-0.75, y +-0.15, 3 cm thick."""
        xs, ys = np.linspace(0.35, 0.75, 201), (-0.15, 0.15)
        zb = self.z0 - self.A - 0.03
        nx = len(xs)
        V = [[x, y, self.f(x)] for x in xs for y in ys] + [[x, y, zb] for x in xs for y in ys]
        t = lambda i, j: 2 * i + j            # noqa: E731
        b = lambda i, j: 2 * nx + 2 * i + j   # noqa: E731
        idx = []
        for i in range(nx - 1):
            idx += [t(i, 0), t(i + 1, 0), t(i, 1), t(i, 1), t(i + 1, 0), t(i + 1, 1)]          # top
            idx += [b(i, 0), b(i, 1), b(i + 1, 0), b(i, 1), b(i + 1, 1), b(i + 1, 0)]          # bottom
            idx += [t(i, 0), b(i, 0), t(i + 1, 0), t(i + 1, 0), b(i, 0), b(i + 1, 0)]          # side -y
            idx += [t(i, 1), t(i + 1, 1), b(i, 1), t(i + 1, 1), b(i + 1, 1), b(i, 1)]          # side +y
        for i in (0, nx - 1):
            idx += [t(i, 0), t(i, 1), b(i, 0), t(i, 1), b(i, 1), b(i, 0)]                    # ends
        vis = p.createVisualShape(p.GEOM_MESH, vertices=V, indices=idx, rgbaColor=self.rgba, **c)
        return p.createMultiBody(0, -1, vis, [0, 0, 0], **c)

    def closest(self, q):
        """Nearest point on the profile: coarse search over +-5 cm, then Newton on
        g(x) = (x - q_x) + (f(x) - q_z) f'(x) = 0."""
        q = np.asarray(q, float)
        xs = q[0] + np.linspace(-0.05, 0.05, 41)
        x = xs[np.argmin((xs - q[0]) ** 2 + (self.f(xs) - q[2]) ** 2)]
        for _ in range(6):
            fp = self.df(x)
            g = (x - q[0]) + (self.f(x) - q[2]) * fp
            dg = 1 + fp * fp + (self.f(x) - q[2]) * self.d2f(x)
            x -= g / dg if abs(dg) > 1e-9 else 0.0
        n = np.array([-self.df(x), 0.0, 1.0])
        return np.array([x, q[1], self.f(x)]), n / np.linalg.norm(n)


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


SURFACES = {"plate": Plate, "slope": Slope, "cylinder": Cylinder, "dome": Dome, "sshape": SShape, "wall": Wall}
