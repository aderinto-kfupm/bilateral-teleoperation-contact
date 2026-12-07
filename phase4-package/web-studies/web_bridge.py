"""Browser side of the user studies (runs inside Pyodide, in a web worker).

The study scripts and bteleop are used UNCHANGED: controller, force observer, surfaces, trial loop, scoring, questionnaires.
This module only swaps what needs a desktop:
  pad            -> input read from shared memory, haptic values posted to the page (WebHID)
  PyBullet window-> a list of shapes and poses the page draws with Three.js
  time.sleep     -> a busy-wait (precise pacing in a worker) that also sends a picture every 4th step (60 Hz)
  dashboard PNGs -> skipped (matplotlib is not shipped to the browser; the traces are saved as usual)

The page provides `webHost`: input (Float64Array), post(json), asset(name, bytes). Input slots:
  0 lx  1 ly  2 ry  3 r2/rt (in the units of the device class)  4 buttons (1 reset, 2 end, 4 view)
  5 camera yaw  6 camera pitch  7 pad connected  8 arrows (1 L, 2 R, 4 U, 8 D, 16 PgUp, 32 PgDn)  9-13 presses of s w v r q
"""
import csv
import dataclasses
import importlib
import io
import json
import shutil
import sys
import time
import traceback
import types
from pathlib import Path

sys.modules["bteleop.experiment.plots"] = types.SimpleNamespace(dashboard=lambda *a, **k: None)
APP = Path(__file__).resolve().parent
sys.path.insert(0, str(APP / "user-studies"))

import study_common as sc                                              # noqa: E402  (also puts bteleop on the path)
import numpy as np                                                     # noqa: E402
import pybullet as pb                                                  # noqa: E402
from bteleop.config import Config                                      # noqa: E402
from bteleop.devices import dualsense, gamepad, operators              # noqa: E402
from bteleop.devices.vib_pattern import VibPattern                     # noqa: E402
from bteleop.experiment import trial                                   # noqa: E402
from bteleop.experiment.metrics import metrics                         # noqa: E402
from bteleop.experiment.scenarios import METHODS                       # noqa: E402
from bteleop.sim.surfaces import SURFACES                              # noqa: E402
from js import webHost as H                                            # noqa: E402
from pyodide.ffi import to_js                                          # noqa: E402

SCRIPTS = ["study1_panel_inspection", "study2_curved_part", "study3_dome_polishing", "study4_wall_marking"]
RESULTS = Path("/results")
VIEW = None                 # the live overlay (None = no trial on screen)
FREE_RUN = False            # True only for a Simulation run: numbers are never sent during a user study
SENT_ASSETS, SENT_FILES = set(), {}


def post(**msg):
    H.post(json.dumps(msg))


def r5(values):
    return [round(float(v), 5) for v in values]


# ------------------------------------------------------------------------------------------------------------- pads
class _Trigger:
    def __init__(self):
        self.mode, self.forces = 0, [0] * 7

    def setMode(self, m):
        self.mode = int(m)

    def setForce(self, i, f):
        self.forces[i] = int(f)


class _Pad:
    """Stands in for pydualsense(): .state is filled from the browser, motors and trigger are posted to it."""

    def __init__(self):
        self.state = types.SimpleNamespace(LX=0, LY=0, RY=0, R2_value=0, options=False, circle=False, triangle=False)
        self.left = self.right = 0
        self.triggerR = _Trigger()
        self.light = types.SimpleNamespace(setColorI=lambda *rgb: post(t="light", rgb=rgb))

    def setLeftMotor(self, v):
        self.left = int(v)

    def setRightMotor(self, v):
        self.right = int(v)

    def close(self):
        pass


class WebDualSense(dualsense.DualSense):
    """DualSense.read() and .render() are inherited, so mapping, rate limit and vibration pattern are the desktop ones."""

    def __init__(self, haptic_cfg, haptics_on=True):
        if not H.input[7]:
            raise SystemExit("[dualsense] no controller: press 'Connect pad' (USB cable), then start again")
        self.cfg, self.haptics_on = haptic_cfg, haptics_on
        self.pattern = VibPattern(haptic_cfg) if haptic_cfg.vib_pattern else None
        self.TriggerModes = types.SimpleNamespace(Off=0, Rigid=1)        # pydualsense's values
        self.ds, self._prev, self._last_out, self._sent = _Pad(), {}, 0.0, None
        self.render(0.0, 0.0)

    def read(self):
        s, i = self.ds.state, H.input
        b = int(i[4])
        s.LX, s.LY, s.RY, s.R2_value = int(i[0]), int(i[1]), int(i[2]), int(i[3])
        s.options, s.circle, s.triangle = bool(b & 1), bool(b & 2), bool(b & 4)
        return super().read()

    def render(self, a_vib, a_trig):
        super().render(a_vib, a_trig)
        d, tr = self.ds, self.ds.triggerR
        out = [d.left, d.right, tr.mode, tr.forces[0], tr.forces[1]]
        if out != self._sent:
            self._sent = out
            post(t="haptic", out=out)


class WebXInput:
    """Backend for bteleop's Gamepad class (the generic test pad)."""

    def state(self, slot):
        i = H.input
        if slot or not i[7]:
            return None
        b = int(i[4])
        buttons = sum(gamepad.BTN[name] for bit, name in ((1, "start"), (2, "b"), (4, "y")) if b & bit)
        return dict(buttons=buttons, lt=0, rt=int(i[3]), lx=int(i[0]), ly=int(i[1]), rx=0, ry=int(i[2]))

    def rumble(self, slot, left, right):
        post(t="rumble", left=left / 65535, right=right / 65535)


class _Keys:
    """PyBullet's keyboard API, fed by the page."""
    KEY_IS_DOWN, KEY_WAS_TRIGGERED = 1, 2
    B3G_LEFT_ARROW, B3G_RIGHT_ARROW, B3G_UP_ARROW, B3G_DOWN_ARROW, B3G_PAGE_UP, B3G_PAGE_DOWN = range(1001, 1007)

    def __init__(self):
        self.count = [H.input[9 + k] for k in range(5)]

    def getKeyboardEvents(self):
        i = H.input
        held = int(i[8])
        ev = {1001 + bit: self.KEY_IS_DOWN for bit in range(6) if held & (1 << bit)}
        for k, ch in enumerate("swvrq"):
            if i[9 + k] != self.count[k]:
                self.count[k] = i[9 + k]
                ev[ord(ch)] = self.KEY_WAS_TRIGGERED
        return ev


class WebKeyboard(operators.Keyboard):
    def __init__(self, cfg):
        self.p, self.cfg, self.push = _Keys(), cfg, 0.0


_make_device = sc.make_device


def make_device(args, cfg, seed):
    if args.operator == "scripted":
        return _make_device(args, cfg, seed)
    if args.operator == "keyboard":
        return WebKeyboard(cfg)
    cfg.haptic.vib_pattern = args.vib_pattern
    if args.operator == "gamepad":
        return gamepad.Gamepad(cfg.haptic, haptics_on=True, wait_s=0.0, backend=WebXInput())
    return WebDualSense(cfg.haptic)


# ------------------------------------------------------------------------------------------------------------ picture
class _Draw:
    """The debug-draw calls Overlay makes, recorded for the page; every other call is real PyBullet."""

    def __init__(self):
        self.lines, self.texts = {}, []

    def __getattr__(self, name):
        return getattr(pb, name)

    def addUserDebugText(self, text, pos, rgb, size, **kw):
        self.texts.append(dict(text=text, pos=r5(pos), rgb=list(rgb)))
        return len(self.texts)

    def addUserDebugLine(self, a, b, rgb, width, replaceItemUniqueId=-1, physicsClientId=0):
        i = replaceItemUniqueId if replaceItemUniqueId >= 0 else len(self.lines)
        self.lines[i] = [r5(a), r5(b), r5(rgb)]
        return i


def _send_mesh(path):
    """Send an .obj with its materials and textures to the page once; returns the name the page knows it by."""
    path = Path(path.replace("\\", "/"))
    name = str(path).split("pybullet_data/")[-1]
    if name in SENT_ASSETS:
        return name
    SENT_ASSETS.add(name)
    text = path.read_text(errors="replace")
    lib = next((ln.split(None, 1)[1].strip() for ln in text.splitlines() if ln.startswith("mtllib ")), None)
    if lib and (path.parent / lib).is_file():
        mtl = (path.parent / lib).read_text(errors="replace")
        for ln in mtl.splitlines():
            if ln.strip().startswith("map_Kd "):
                tex = path.parent / ln.split(None, 1)[1].strip()
                if tex.is_file():
                    H.asset(str(tex).split("pybullet_data/")[-1], to_js(tex.read_bytes()))
        H.asset(str(path.parent / lib).split("pybullet_data/")[-1], to_js(mtl.encode()))
    H.asset(name, to_js(text.encode()))
    return name


def _pose(cid, body, link, lpos, lorn):
    """World pose of a visual shape: its offset is given in the URDF link frame, not the centre-of-mass frame."""
    if link < 0:                                                      # PyBullet reports the base at its centre of mass
        pos, orn = pb.getBasePositionAndOrientation(body, physicsClientId=cid)
        inertial = pb.getDynamicsInfo(body, -1, physicsClientId=cid)[3:5]
        pos, orn = pb.multiplyTransforms(pos, orn, *pb.invertTransform(*inertial))
    else:
        pos, orn = pb.getLinkState(body, link, computeForwardKinematics=True, physicsClientId=cid)[4:6]
    return pb.multiplyTransforms(pos, orn, lpos, lorn)


def _send_scene(scene, texts):
    cid = scene.cid
    shapes, moving = [], []
    for i in range(pb.getNumBodies(physicsClientId=cid)):
        body = pb.getBodyUniqueId(i, physicsClientId=cid)
        for v in pb.getVisualShapeData(body, physicsClientId=cid):
            link, kind, dims, mesh, lpos, lorn, rgba = v[1:8]
            pos, orn = _pose(cid, body, link, lpos, lorn)
            shape = dict(type=kind, dims=r5(dims), rgba=r5(rgba), pos=r5(pos), orn=r5(orn))
            if kind == pb.GEOM_MESH:
                shape["mesh"] = _send_mesh(mesh.decode())
            if body in (scene.robot, scene.probe):
                shape["moving"] = len(moving)
                moving.append((body, link, lpos, lorn))
            shapes.append(shape)
    distance, yaw, pitch, target = scene.surf.overview
    post(t="scene", shapes=shapes, texts=texts, camera=[distance, yaw, pitch, r5(target)])
    return moving


class WebOverlay(trial.Overlay):
    """The desktop Overlay (path strip, labels, force arrow, markers, close-up camera frames), drawn by the page."""

    def __init__(self, scene, name, hud=False, view="all", inset="window"):
        global VIEW
        S = scene.surf
        self.s, self.S, self.name, self.hud, self.ids = scene, S, name, False, {}
        self.view, self.inset, self.cv2, self.k = view, "off", None, 0     # inset "off": follow() only smooths
        self.p = _Draw()
        c = dict(physicsClientId=scene.cid)
        self._path_strip(c)
        self._labels(c)
        self.cam_target, self.cam_n, self.frame = S.path[0].copy(), S.n0.copy(), (S.e1, S.e2)
        self.moving = _send_scene(scene, self.p.texts)
        self.sample = None
        VIEW = self

    def update(self, tip, f_true, out, phase):
        super().update(tip, f_true, out, phase)                       # force arrow and markers
        if not FREE_RUN:                                              # a study participant must not see numbers
            return
        near, n = self.S.closest(tip)
        self.sample = dict(t=round(max(0, CLOCK.n - CLOCK.SETTLE) * Config().sim.dt, 3),
                           fn=round(max(0.0, -float(n @ f_true)), 2), est=round(float(out["fn"]), 2),
                           felt=round(float(out["fb"]), 2), vib=round(float(out["a_vib"]), 3),
                           trig=round(float(out["a_trig"]), 3), sat=bool(out["saturated"]),
                           off=round(1e3 * float(np.min(np.linalg.norm(self.S.path - near, axis=1))), 2))

    def send(self):
        cid = self.s.cid
        pose = []
        for body, link, lpos, lorn in self.moving:
            pos, orn = _pose(cid, body, link, lpos, lorn)
            pose += r5(pos) + r5(orn)
        tiles = []
        for name in trial.VIEWS:
            eye, up = self._eye_up(name)
            tiles.append([r5(eye), r5(self.cam_target), r5(up)])
        post(t="frame", pose=pose, lines=list(self.p.lines.values()), tiles=tiles, view=self.view, m=self.sample)

    def close(self):
        global VIEW
        VIEW = None


class _Clock:
    """trial.time: precise pacing by busy-waiting (this worker does nothing else) and a count for the real-time factor."""
    perf_counter = staticmethod(time.perf_counter)
    SETTLE = int(Config().task.settle_s / Config().sim.dt)      # run_trial's first calls are the settle, not the trial

    def reset(self):
        self.n, self.first, self.last = 0, 0.0, 0.0

    def sleep(self, seconds):
        end = time.perf_counter() + seconds
        if VIEW is not None and self.n % 4 == 0:
            VIEW.send()
        while time.perf_counter() < end:
            pass
        self.n += 1
        self.last = time.perf_counter()
        if self.n == self.SETTLE:
            self.first = self.last


class _Camera:
    """trial.pb: the live camera (so that the stick follows the view the person turned) and the error class."""
    error = pb.error

    @staticmethod
    def getDebugVisualizerCamera(physicsClientId=0):
        return [None] * 8 + [H.input[5], H.input[6]]


CLOCK = _Clock()
CLOCK.reset()
_Scene = trial.Scene
trial.Scene = lambda cfg, gui=False: _Scene(cfg, gui=False)
trial.Overlay, trial.time, trial.pb = WebOverlay, CLOCK, _Camera
sc.make_device = make_device


# ------------------------------------------------------------------------------------------------- results and timing
def sync(pid):
    """Send every result file that changed since the last call to the page, which uploads it."""
    root = RESULTS / pid
    for f in sorted(root.rglob("*")) if root.exists() else []:
        if f.is_file() and f.suffix in (".json", ".csv"):
            text = f.read_text()
            if SENT_FILES.get(str(f)) != hash(text):
                SENT_FILES[str(f)] = hash(text)
                post(t="file", path=f.relative_to(root).as_posix(), text=text)


_run_one = sc.run_one


def run_one(study, args, outdir, device, name, block, label, practice, seed):
    """Records how close the browser stayed to real time: a slow computer would make the arm move in slow motion."""
    CLOCK.reset()
    m = _run_one(study, args, outdir, device, name, block, label, practice, seed)
    if CLOCK.n > CLOCK.SETTLE:
        sim, wall = (CLOCK.n - CLOCK.SETTLE) * Config().sim.dt, CLOCK.last - CLOCK.first
        sc.append_csv(outdir / "timing.csv", dict(block=block, condition=name, trial=label, sim_s=round(sim, 3),
                                                  wall_s=round(wall, 3), rtf=round(sim / wall, 3)))
        post(t="timing", rtf=sim / wall)
        print(f"[web] real-time factor {sim / wall:.3f} (1 = real time)")
    return m


sc.run_one = run_one
_send = sc.JsonIO._send


def _send_and_sync(self, kind, **payload):
    sync(sys.argv[sys.argv.index("--participant") + 1])
    return _send(self, kind, **payload)


sc.JsonIO._send = _send_and_sync
sc.git_rev = lambda: (APP / "REVISION").read_text().strip()


# ------------------------------------------------------------------------------------------------- called by the page
def _study(script):
    return importlib.import_module(script).STUDY


def meta():
    return json.dumps([dict(script=s, key=_study(s).key, title=_study(s).title, story=_study(s).story) for s in SCRIPTS])


def briefing(script, operator):
    return json.dumps(sc.briefing_payload(_study(script), operator))


def order(script, pid):
    return "  ->  ".join(sc.condition_order(_study(script).conditions, sc.participant_index(pid)))


def _free_device(req, cfg):
    """The operator of a Simulation run; the page's "End run" button (input[14]) ends it like Circle does."""
    if req["operator"] in ("auto", "careless"):
        device = operators.Scripted(cfg, push=1.0, reactive=req["operator"] == "auto")
    else:
        device = make_device(types.SimpleNamespace(operator=req["operator"], vib_pattern=req["vib"]), cfg, 0)
    read = device.read

    def read_or_end():
        u = read()
        u.end = u.end or bool(H.input[14])
        return u

    device.read = read_or_end
    return device


def simulate(request):
    """One free run to show the system: nothing is saved or uploaded.
    request: {surface, method, guide, operator, vib}; operator "auto" / "careless" = nobody holds a pad."""
    global FREE_RUN
    req = json.loads(request)
    code, error, device = 0, "", None
    try:
        mode, haptic = METHODS[req["method"]]
        METHODS["free"] = (dataclasses.replace(mode, guide=bool(req["guide"])), haptic)
        cfg = Config()
        cfg.sim.surface, cfg.haptic.vib_pattern = req["surface"], bool(req["vib"])
        auto = req["operator"] in ("auto", "careless")
        cfg.task.timeout_s = 15.0 + SURFACES[req["surface"]](0.0).length / 0.025 if auto else 120.0
        FREE_RUN, rows = True, None
        while rows is None:                                            # None = restart was pressed
            if device is None or auto:
                device = _free_device(req, cfg)
                if hasattr(device, "haptics_on"):
                    device.haptics_on = haptic
            CLOCK.reset()
            rows, info = trial.run_trial(cfg, "free", device, gui=True, verbose=False)
        if rows:
            m = metrics(rows, cfg, info)
            text = io.StringIO()
            w = csv.DictWriter(text, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
            post(t="summary", m=m, csv=text.getvalue())
            if CLOCK.n > CLOCK.SETTLE:
                post(t="timing", rtf=(CLOCK.n - CLOCK.SETTLE) * Config().sim.dt / (CLOCK.last - CLOCK.first))
            print(f"[sim] {req['surface']} {req['method']}{' + path help' if req['guide'] else ''}, {req['operator']}: "
                  f"{'PASS' if m['success'] else 'FAIL ' + m['fail_reason']}  peak {m['fn_peak']} N  "
                  f"mean {m['fn_mean']} N  off line {m['path_err_rms_mm']} mm  covered {m['coverage_pct']} %")
    except SystemExit as e:
        code, error = (1, str(e.code)) if e.code else (0, "")
    except BaseException:
        code, error = 1, traceback.format_exc()[-1500:]
    finally:
        FREE_RUN = False
        if device is not None:
            device.close()
    post(t="done", code=code, error=error)


def run(request):
    """request: {script, pid, argv, files: {path: text} saved earlier for this participant (resume)}."""
    req = json.loads(request)
    pid = req["pid"]
    shutil.rmtree(RESULTS, ignore_errors=True)
    SENT_FILES.clear()
    for rel, text in req["files"].items():
        f = RESULTS / pid / rel
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(text)
        SENT_FILES[str(f)] = hash(f.read_text())                      # already on the server
    sys.argv = [req["script"], "--participant", pid, *req["argv"], "--out", str(RESULTS)]
    code, error = 0, ""
    try:
        sc.run_study(_study(req["script"]))
    except SystemExit as e:
        code, error = (1, str(e.code)) if e.code else (0, "")
    except BaseException:                                              # shown to the experimenter
        code, error = 1, traceback.format_exc()[-1500:]
    finally:
        sync(pid)
    post(t="done", code=code, error=error)
