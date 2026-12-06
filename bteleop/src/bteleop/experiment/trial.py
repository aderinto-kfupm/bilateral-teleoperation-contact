"""One trial: settle and tare, then the operator loop, logging everything at 240 Hz.

The controller sees only what a real Franka gives: the joint-torque force estimate (default) or, for
comparison, the ideal PyBullet contact force (force_source="ideal"). Safety and success are always scored on
the TRUE contact force and the true geometry. Works on every surface in sim/surfaces.py: the stick axes, the
nominal normal, the path and the cameras all come from the surface.
"""
import time

import numpy as np
import pybullet as pb

from ..control.controller import Controller
from ..estimation.force_observer import MomentumObserver
from ..sim.scene import Scene, _quat
from .scenarios import METHODS

VIEWS = ["side", "wide", "top", "behind"]
MODES = ["all"] + VIEWS + [None]          # "all" = 2x2 grid; Triangle / V cycles


class Overlay:
    """GUI aids. Main window: overview (mouse to rotate/zoom). Close-up: cameras that follow the probe, in a resizable
    window at the top right (inset="window", needs opencv-python) or PyBullet's fixed-size preview pane (inset="panel").
    Every tile is built on the STICK frame (a = stick right, b = stick up, n = surface normal): in all of them, stick right
    moves the probe to the right of the tile and stick up moves it forward / up the tile.
      side   : level with the surface, looking along b -> the gap under the probe
      wide   : behind and above, farther away -> the probe on the surface, like the main window but following it
      top    : steeply from above and behind (straight down is blocked by the hand) -> position on the yellow path
      behind : just behind the probe, looking along b -> first-person view of the way ahead
    Also: the path as a thin yellow strip (a visual body, so the cameras see it), red force arrow, green operator
    and blue robot markers, optional text."""

    INSET_PX = (640, 480)
    INSET_EVERY = 20                  # render the close-up every 20 steps (12 Hz)
    WIN = "close-up (Triangle: all / side / wide / top / behind / off)"

    def __init__(self, scene, name, hud=False, view="all", inset="window"):
        import pybullet as p
        self.p, self.s, self.name, self.hud, self.ids = p, scene, name, hud, {}
        self.view, self.inset = view, inset
        S, c = scene.surf, dict(physicsClientId=scene.cid)
        self.S = S
        self._path_strip(c)
        self._labels(c)
        d, yaw, pitch, tgt = S.overview
        p.resetDebugVisualizerCamera(d, yaw, pitch, tgt, **c)
        self.cam_target = S.path[0].copy()
        self.cam_n = S.n0.copy()
        self.frame = (S.e1, S.e2)                 # stick right / up in world axes; run_trial passes the live screen-aligned pair
        self.cv2 = None
        if inset == "window":
            try:
                import cv2
                self.cv2 = cv2
            except ImportError:
                print("[gui] opencv-python is not installed (pip install opencv-python): close-up shown in "
                      "PyBullet's preview pane instead")
                inset = self.inset = "panel"
        if self.cv2:
            self._open_window()
        elif inset == "panel":
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1, **c)
            p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 1, **c)
            p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0, **c)
            p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0, **c)
        self.k = 0

    def _path_strip(self, c):
        """The path as thin yellow boxes lying on the surface (no collision), ~5 mm per segment."""
        p, S = self.p, self.S
        idx = list(range(0, len(S.path), 5)) + [len(S.path) - 1]
        for i0, i1 in zip(idx[:-1], idx[1:]):
            a, b = S.path[i0], S.path[i1]
            L = float(np.linalg.norm(b - a))
            if L < 1e-6:
                continue
            t = (b - a) / L
            n = S.closest((a + b) / 2)[1]
            bn = np.cross(n, t)
            vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[L / 2 + 5e-4, 0.0015, 0.0002],
                                      rgbaColor=[1, 0.8, 0, 1], **c)
            p.createMultiBody(0, -1, vis, ((a + b) / 2 + n * 0.0003).tolist(),
                              _quat(np.c_[t, bn, n]), **c)

    def _labels(self, c):
        """START and FINISH captions floating above the two markers (the markers themselves are in sim/decor.py)."""
        p, S = self.p, self.S
        a, b = S.path[0], S.path[-1]
        marks = ([(a, "START / FINISH", [0.1, 0.5, 0.15])] if np.linalg.norm(a - b) < 0.02 else
                 [(a, "START", [0.1, 0.5, 0.15]), (b, "FINISH", [0.75, 0.1, 0.1])])
        for pt, text, rgb in marks:
            p.addUserDebugText(text, (pt + S.closest(pt)[1] * 0.05).tolist(), rgb, 1.3, **c)

    def _open_window(self):
        """Resizable window (the image scales with it), at the top right of the screen, kept above PyBullet."""
        cv2, (w, h) = self.cv2, self.INSET_PX
        try:
            import ctypes
            screen_w = ctypes.windll.user32.GetSystemMetrics(0)          # Windows
        except Exception:
            screen_w = 1920
        cv2.namedWindow(self.WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(self.WIN, w, h)
        cv2.moveWindow(self.WIN, max(0, screen_w - w - 20), 40)
        try:
            cv2.setWindowProperty(self.WIN, cv2.WND_PROP_TOPMOST, 1)
        except Exception:
            pass
        cv2.imshow(self.WIN, np.full((h, w, 3), 200, np.uint8))
        cv2.waitKey(1)

    def next_view(self):
        self.view = MODES[(MODES.index(self.view) + 1) % len(MODES)]
        if self.view is None and self.cv2:
            w, h = self.INSET_PX
            self.cv2.imshow(self.WIN, np.full((h, w, 3), 60, np.uint8))
            self.cv2.waitKey(1)

    def _frame(self):
        """Camera frame at the probe: n (smoothed normal), a = stick-right axis and b = stick-up axis (b = n x a), both
        projected on the tangent plane."""
        n = self.cam_n / np.linalg.norm(self.cam_n)
        a = self.frame[0] - (self.frame[0] @ n) * n
        a /= np.linalg.norm(a)
        return n, a, np.cross(n, a)

    def _eye_up(self, name):
        """Camera position and 'up' hint of a tile; every tile looks along +b with up = n, so its screen right is a."""
        n, a, b = self._frame()
        tgt = self.cam_target
        s, c = np.sin(np.radians(60)), np.cos(np.radians(60))
        return {"side": (tgt - 0.05 * b, n), "behind": (tgt - 0.06 * b + 0.003 * n, n),
                "wide": (tgt - 0.16 * b + 0.10 * n, n), "top": (tgt + 0.10 * (s * n - c * b), n)}[name]

    def _render(self, name, w, h):
        p = self.p
        tgt = self.cam_target
        eye, up = self._eye_up(name)
        view = p.computeViewMatrix(eye.tolist(), tgt.tolist(), up.tolist())
        proj = p.computeProjectionMatrixFOV(50, w / h, 0.005, 3.0)
        img = p.getCameraImage(w, h, view, proj, renderer=p.ER_BULLET_HARDWARE_OPENGL,
                               flags=p.ER_NO_SEGMENTATION_MASK, physicsClientId=self.s.cid)[2]
        return np.reshape(np.asarray(img, np.uint8), (h, w, 4))[:, :, :3]

    def follow(self, tip, frame=None):
        """Advance the close-up: aim it at the surface just below the probe, render it every INSET_EVERY steps.
        frame = (stick right, stick up) in world axes; the tiles are built on it (default: the scene axes e1, e2)."""
        if frame is not None:
            self.frame = frame
        self.k += 1
        c, n = self.S.closest(tip)
        self.cam_target += 0.05 * (c + n * 0.001 - self.cam_target)   # eye level = just above the surface
        self.cam_n += 0.05 * (n - self.cam_n)
        if self.view is None or self.inset == "off" or self.k % self.INSET_EVERY:
            return
        W, H = self.INSET_PX
        if not self.cv2:                                          # preview pane: one view only
            self._render("side" if self.view == "all" else self.view, W, H)
            return
        cv2 = self.cv2
        if self.view == "all":
            tiles = []
            for name in VIEWS:
                t = np.ascontiguousarray(self._render(name, W // 2, H // 2)[:, :, ::-1])
                cv2.putText(t, name, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 20), 2, cv2.LINE_AA)
                tiles.append(t)
            img = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
            img[H // 2 - 1:H // 2 + 1, :] = 255
            img[:, W // 2 - 1:W // 2 + 1] = 255
        else:
            img = np.ascontiguousarray(self._render(self.view, W, H)[:, :, ::-1])
            cv2.putText(img, self.view, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (20, 20, 20), 2, cv2.LINE_AA)
        cv2.imshow(self.WIN, img)
        cv2.waitKey(1)

    def close(self):
        if self.cv2:
            try:
                self.cv2.destroyWindow(self.WIN)
            except Exception:
                pass

    def _line(self, key, a, b, rgb, w=4):
        self.ids[key] = self.p.addUserDebugLine(list(a), list(b), rgb, w, replaceItemUniqueId=self.ids.get(key, -1),
                                                physicsClientId=self.s.cid)

    def update(self, tip, f_true, out, phase):
        fn = out["fn"]
        self._line("f", tip, tip - f_true * 0.006, [min(1, 0.3 + fn / 12), 0.1, 0.1], 5)
        for k, rgb in (("p_h", [0, 0.8, 0]), ("p_c", [0, 0.4, 1])):
            q = out[k]
            self._line(k, q - self.S.e1 * 0.012, q + self.S.e1 * 0.012, rgb)
        if self.hud:
            txt = (f"{self.name} [{phase}] fn={fn:5.1f}N  cue vib={out['a_vib']:.2f} trig={out['a_trig']:.2f}  "
                   f"sat={'ON' if out['saturated'] else 'off'}")
            pos = (self.S.path[0] + self.S.n0 * 0.15 + self.S.e2 * 0.05).tolist()
            self.ids["txt"] = self.p.addUserDebugText(txt, pos, [0, 0, 0], 1.3, replaceItemUniqueId=self.ids.get("txt", -1),
                                                      physicsClientId=self.s.cid)


class Progress:
    """Monotone progress along the path: nearest path point searched forward from the last one (a closed path
    such as the dome ring does not finish at the start). The arc length may grow by at most 1.2 x the distance
    the tip has moved (+2 mm), so a tip that cuts across the path (e.g. between letters) cannot skip ahead."""

    def __init__(self, S, window=0.03):
        self.S, self.k, self.last = S, 0, None
        self.win = max(5, int(np.searchsorted(S.s_path, window)))

    def update(self, tip):
        S = self.S
        c = S.closest(tip)[0]
        if self.last is None:
            self.last, self.budget = c.copy(), 0.0
        self.budget += 1.2 * float(np.linalg.norm(c - self.last))
        self.last = c.copy()
        s_max = S.s_path[self.k] + self.budget + 0.002
        hi = min(len(S.path), self.k + self.win, int(np.searchsorted(S.s_path, s_max, side="right")))
        hi = max(hi, self.k + 1)
        j = self.k + int(np.argmin(np.linalg.norm(S.path[self.k:hi] - c, axis=1)))
        self.budget = max(0.0, self.budget - (S.s_path[j] - S.s_path[self.k]))
        self.k = j
        return j, float(np.linalg.norm(S.path[j] - c))


def _path_ref(S, k, c):
    """(nearest path point, fixture direction) for the guidance fixture. The direction points to the path
    point guide_preview ahead, so at a sharp corner (letters) it already turns into the next stroke."""
    j = min(len(S.path) - 1, int(np.searchsorted(S.s_path, S.s_path[k] + c.guide_preview)))
    d = S.path[j] - S.path[k]
    return S.path[k], (d if np.linalg.norm(d) > 1e-6 else S.tangent[k])


def run_trial(cfg, name, device, gui=False, hud=False, force_source="estimated", verbose=True,
              view="all", inset="window", observer=None):
    """Returns (rows, info). rows is None if the operator asked for a reset."""
    mode, haptic = METHODS[name]
    sc = Scene(cfg, gui=gui)
    S = sc.surf
    ob = observer(sc) if observer else MomentumObserver(sc, cfg.obs)
    r, dt, task = cfg.sim.probe_radius, cfg.sim.dt, cfg.task
    c0, n0 = S.closest(S.path[0])
    p0 = c0 + n0 * (r + task.start_height)
    overlay = Overlay(sc, name, hud, view, inset) if gui else None
    human = device.name in ("dualsense", "gamepad", "keyboard")
    stick = (S.s1, S.s2)                    # left stick -> world axes, aligned with the main camera (updated live in the GUI)
    if hasattr(device, "bind"):
        device.bind(S)

    # settle at the start pose, then tare the force estimate (still, in free space)
    for _ in range(int(task.settle_s / dt)):
        sc.command_tip(p0)
        sc.step()
        ob.update(*sc.joint_state())
        if gui:
            time.sleep(dt)
    ob.tare()
    ctrl = Controller(cfg, mode, p0, n0=S.n0)
    prog = Progress(S)
    if verbose and human:
        print(f"[trial] {name} on {S.name}: approach with the right stick, hold R2 to push, follow the yellow path "
              f"({100 * S.length:.0f} cm) to its end within {task.timeout_s:.0f} s. "
              f"Triangle = close-up view, Options = reset, Circle = end.")

    rows, t, done_t, phase, out = [], 0.0, None, "run", None
    try:
        while t < task.timeout_s:
            t0 = time.perf_counter()
            q, dq, tau = sc.joint_state()
            f_est = ob.update(q, dq, tau)
            f_true = sc.true_contact_force()
            tip, vel = sc.tip()
            k, path_err = prog.update(tip)
            _, n_true = S.closest(tip)
            f_ctrl = f_est if force_source == "estimated" else f_true
            if hasattr(device, "observe"):
                device.observe(dict(contact=bool(out and out["contact"]), tip=tip, k=k,
                                    a_vib=out["a_vib"] if out else 0.0, a_trig=out["a_trig"] if out else 0.0))
            u = device.read()
            if u.reset:
                if overlay:
                    overlay.close()
                sc.close()
                return None, None
            if human and cfg.haptic.screen_stick:
                if gui and len(rows) % 12 == 0:                      # follow the main window's camera, also if the viewer turns it
                    cam = pb.getDebugVisualizerCamera(physicsClientId=sc.cid)
                    if len(cam) > 9:
                        stick = S.stick_frame(cam[8], cam[9])
                v_world = u.vx * stick[0] + u.vy * stick[1]
            else:                                                    # scripted operators work in the scene axes
                v_world = u.vx * S.e1 + u.vy * S.e2
            out = ctrl.step(u, f_ctrl, tip, vel, n_true, v_world=v_world, path_ref=_path_ref(S, k, cfg.ctrl))
            margin = sc.command_tip(out["p_c"])
            if haptic:
                device.render(out["a_vib"], out["a_trig"])
            t1 = time.perf_counter()
            sc.step()
            t += dt

            fn_true = max(0.0, -float(n_true @ f_true))
            fn_est = max(0.0, -float(n_true @ f_est))
            ang = float(np.degrees(np.arccos(np.clip(out["n"] @ n_true, -1, 1))))
            s_k = float(S.s_path[k])
            if u.end or s_k >= S.length - 0.003:
                phase = "done"
            dist = {key: S.signed_dist(out[key]) - r for key in ("p_h", "p_d", "p_c")}
            rows.append(dict(
                t=t, phase=phase, u1=u.vx, u2=u.vy, vh=u.vh, push=u.push,
                **{f"tip_{a}": tip[i] for i, a in enumerate("xyz")},
                d_ref=dist["p_h"], d_sat=dist["p_d"], d_cmd=dist["p_c"], gap=sc.gap(tip),
                **{f"fe_true_{a}": f_true[i] for i, a in enumerate("xyz")},
                **{f"fe_est_{a}": f_est[i] for i, a in enumerate("xyz")},
                fn_true=fn_true, fn_est=fn_est, fn_ctrl=out["fn"], f_hn=out["f_hn"], fb=out["fb"],
                a_vib=out["a_vib"], a_trig=out["a_trig"], saturated=int(out["saturated"]),
                contact_true=int(fn_true > cfg.obs.contact_thr), progress=s_k, path_err=path_err,
                normal_err_deg=ang, joint_margin=margin, ctrl_ms=(t1 - t0) * 1e3))
            if overlay:
                if u.view:
                    overlay.next_view()
                overlay.follow(tip, stick if (human and cfg.haptic.screen_stick) else None)
                if len(rows) % 6 == 0:
                    overlay.update(tip, f_true, out, phase)
            if gui:
                time.sleep(max(0.0, dt - (time.perf_counter() - t0)))
            if phase == "done":
                done_t = done_t if done_t is not None else t
                if t - done_t > 0.5:
                    break
        else:
            if verbose and human:
                print(f"[trial] time limit ({task.timeout_s:.0f} s) reached")
    except KeyboardInterrupt:
        print("[trial] interrupted: saving what was logged")
    except pb.error as e:                                   # PyBullet window closed or GUI lost
        print(f"[trial] PyBullet disconnected ({e}): the window was closed or the GUI stopped. "
              f"Saving what was logged ({len(rows) * dt:.1f} s).")
    finally:
        if haptic:
            device.render(0.0, 0.0)
        if overlay:
            overlay.close()
    if hasattr(ob, "close"):
        ob.close()
    try:
        sc.close()
    except pb.error:
        pass
    return rows, dict(name=name, surface=S.name, operator=device.name, force_source=force_source,
                      path_length=S.length)
