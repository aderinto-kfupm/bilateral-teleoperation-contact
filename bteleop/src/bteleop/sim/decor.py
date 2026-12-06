"""Visual-only scenery that makes each inspection surface look like its user-study scenario:
an aircraft panel (plate), a pipe with a weld seam (cylinder), a pressure-vessel end cap with a dull band to polish (dome)
and a framed board with a chalk tray (wall), plus a green START and a red FINISH disc on every path.

Every body is created with collision shape -1, so it can never touch the probe: contact forces, the estimate, the scoring
and all results are exactly what they are without it (tests/test_decor.py checks this). Turn it off with
SimConfig.scenery = False (the simulation studies do not need it).
"""
import numpy as np
import pybullet as p

GREEN, RED, GREY = [0.10, 0.70, 0.20, 1], [0.85, 0.10, 0.10, 1], [0.55, 0.57, 0.60, 1]
WOOD, STEEL = [0.55, 0.38, 0.22, 1], [0.33, 0.36, 0.40, 1]


class _Maker:
    def __init__(self, c):
        self.c, self.ids = c, []

    def add(self, shape, pos, rgba, orn=(0, 0, 0, 1), **kw):
        vis = p.createVisualShape(shape, rgbaColor=rgba, **kw, **self.c)
        self.ids.append(p.createMultiBody(0, -1, vis, [float(v) for v in pos], [float(v) for v in orn], **self.c))

    def box(self, half, pos, rgba, orn=(0, 0, 0, 1)):
        self.add(p.GEOM_BOX, pos, rgba, orn, halfExtents=list(half))

    def cyl(self, radius, length, pos, rgba, orn=(0, 0, 0, 1)):
        self.add(p.GEOM_CYLINDER, pos, rgba, orn, radius=radius, length=length)

    def disc(self, S, pt, radius, rgba, lift):
        """A flat disc lying on the surface at pt."""
        from .scene import _quat, _rot_between          # imported here: scene.py imports this module
        n = S.closest(pt)[1]
        self.cyl(radius, 0.0006, np.asarray(pt) + n * lift, rgba, _quat(_rot_between([0, 0, 1], n)))

    def flag(self, S, i, rgba, side):
        """A 7 cm pole with a flag, standing on the surface 3.5 cm to one side of path point i (visible from far away)."""
        from .scene import _quat, _rot_between
        k = i if i >= 0 else len(S.path) - 1
        pt = np.asarray(S.path[k])
        t = np.asarray(S.path[min(k + 5, len(S.path) - 1)]) - np.asarray(S.path[max(k - 5, 0)])
        n = S.closest(pt)[1]
        t = t - (t @ n) * n
        t /= np.linalg.norm(t)
        bn = np.cross(n, t)
        base = pt + bn * side * 0.035
        self.cyl(0.0015, 0.07, base + n * 0.035, GREY, _quat(_rot_between([0, 0, 1], n)))
        self.box([0.016, 0.0015, 0.010], base + n * 0.060 + t * 0.016, rgba, _quat(np.c_[t, bn, n]))

    def strip(self, S, pts, half_w, half_h, lift, rgba, lateral=0.0, step=4):
        """A thin band following the polyline pts on the surface (same construction as the yellow path strip)."""
        from .scene import _quat
        idx = list(range(0, len(pts), step))
        if idx[-1] != len(pts) - 1:
            idx.append(len(pts) - 1)
        for i0, i1 in zip(idx[:-1], idx[1:]):
            a, b = np.asarray(pts[i0]), np.asarray(pts[i1])
            L = float(np.linalg.norm(b - a))
            if L < 1e-6:
                continue
            t = (b - a) / L
            n = S.closest((a + b) / 2)[1]
            bn = np.cross(n, t)
            self.box([L / 2 + 5e-4, half_w, half_h], (a + b) / 2 + bn * lateral + n * lift, rgba, _quat(np.c_[t, bn, n]))


def _plate(S, m):
    """Aircraft skin panel: livery stripes and rows of rivets near the edge."""
    top, cx = S.top, 0.55
    m.box([0.25, 0.014, 0.0002], [cx, 0.10, top + 0.0004], [0.10, 0.20, 0.45, 1])
    m.box([0.25, 0.004, 0.0002], [cx, 0.13, top + 0.0004], [0.80, 0.10, 0.10, 1])
    for x in np.arange(cx - 0.23, cx + 0.231, 0.04):
        for y in (-0.18, 0.18):
            m.cyl(0.0025, 0.0008, [x, y, top + 0.0004], GREY)
    for y in np.arange(-0.14, 0.141, 0.04):
        for x in (cx - 0.23, cx + 0.23):
            m.cyl(0.0025, 0.0008, [x, y, top + 0.0004], GREY)


def _pipe(S, m):
    """Pipe: a circumferential weld seam (two ridges and a heat-tinted band) across the crown, and end flanges."""
    R, cc = S.R, S.cc
    th = np.radians(np.linspace(-45, 45, 91))
    arc = np.c_[cc[0] + R * np.sin(th), np.zeros_like(th), cc[2] + R * np.cos(th)]
    m.strip(S, arc, 0.020, 0.0001, 0.0001, [0.62, 0.55, 0.46, 1], step=3)
    for lat in (-0.006, 0.006):
        m.strip(S, arc, 0.003, 0.0004, 0.0004, [0.45, 0.30, 0.18, 1], lateral=lat, step=3)
    orn = p.getQuaternionFromEuler([np.pi / 2, 0, 0])
    for y in (-0.19, 0.19):
        m.cyl(R + 0.012, 0.02, [cc[0], y, cc[2]], STEEL, orn)


def _dome(S, m):
    """Pressure-vessel end cap: a dull oxidised band along the ring to polish, and a bolted base flange."""
    m.strip(S, S.path, 0.014, 0.0002, 0.0002, [0.55, 0.50, 0.46, 1], step=8)
    z = S.top - 0.14                                   # table top
    m.cyl(0.215, 0.014, [S.sc[0], 0, z + 0.007], STEEL)
    for a in np.linspace(0, 2 * np.pi, 16, endpoint=False):
        m.cyl(0.006, 0.008, [S.sc[0] + 0.203 * np.cos(a), 0.203 * np.sin(a), z + 0.018], [0.65, 0.67, 0.70, 1])


def _wall(S, m):
    """Framed board with a chalk tray and some chalk."""
    xw, z0 = S.xw, S.table_z
    m.box([0.03, 0.272, 0.006], [xw - 0.03, 0, z0 + 0.006], WOOD)
    m.box([0.014, 0.272, 0.011], [xw - 0.004, 0, z0 + 0.511], WOOD)
    for y in (-0.261, 0.261):
        m.box([0.014, 0.011, 0.261], [xw - 0.004, y, z0 + 0.25], WOOD)
    orn = p.getQuaternionFromEuler([np.pi / 2, 0, 0])
    for k in range(3):
        m.cyl(0.004, 0.05, [xw - 0.03, -0.10 + 0.03 * k, z0 + 0.016], [0.95, 0.95, 0.90, 1], orn)


_SCENES = {"plate": _plate, "cylinder": _pipe, "dome": _dome, "wall": _wall}


def decorate(S, c):
    """Build the scenery for surface S in the physics client given by c (dict(physicsClientId=...)). Returns the body ids."""
    m = _Maker(c)
    _SCENES.get(S.name, lambda *_: None)(S, m)
    closed = np.linalg.norm(S.path[0] - S.path[-1]) < 0.02              # a ring starts and finishes at the same place
    m.disc(S, S.path[0], 0.018, GREEN, 0.0006)                          # START
    m.disc(S, S.path[-1], 0.012, RED, 0.0010)                           # FINISH (on top of START for a closed ring)
    m.flag(S, 0, GREEN, +1)
    m.flag(S, -1, RED, -1 if closed else +1)
    return m.ids
