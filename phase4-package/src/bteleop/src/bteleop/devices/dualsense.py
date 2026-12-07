"""PS5 DualSense through pydualsense (HID): sticks and R2 in, rumble and R2 resistance out.

Pygame cannot drive the adaptive triggers, so the pad is opened directly over HID. pydualsense runs
a background thread that reads the input report and writes the output report continuously; this
class only sets the values it sends.

Mapping
  left stick        -> tangential velocity (x right, y up)
  right stick, vert -> height setpoint (coarse approach / lift)
  R2 travel         -> push depth below the height setpoint (fine, position-like, like a stylus)
  R2 resistance     <- a_trig (feedback force); rumble motors <- a_vib
  Options = reset, Circle = end, Triangle = camera view

Close Steam, DS4Windows and DSX first: they can hide or claim the pad. USB-C is the most reliable link.
"""
import time

from .base import Device, OperatorInput
from .vib_pattern import VibPattern


def _axis(raw: int, deadzone: float) -> float:
    v = max(-1.0, min(1.0, raw / 127.0))
    if abs(v) < deadzone:
        return 0.0
    return (abs(v) - deadzone) / (1 - deadzone) * (1 if v > 0 else -1)


class DualSense(Device):
    name = "dualsense"
    _on = False                          # the last report sent had a motor or the trigger active

    def __init__(self, haptic_cfg, haptics_on: bool = True, wait_s: float = 10.0):
        try:
            from pydualsense import TriggerModes, pydualsense
        except ImportError as e:
            raise SystemExit("[dualsense] pydualsense is not installed: pip install pydualsense") from e
        self.cfg, self.haptics_on, self.TriggerModes = haptic_cfg, haptics_on, TriggerModes
        self.pattern = VibPattern(haptic_cfg) if haptic_cfg.vib_pattern else None
        t0, err = time.time(), None
        while True:
            try:
                self.ds = pydualsense()
                self.ds.init()
                break
            except Exception as e:                      # no device yet, or claimed by another program
                err = e
                if time.time() - t0 > wait_s:
                    raise SystemExit(f"[dualsense] could not open the controller ({err}). Connect it by USB-C, "
                                     "close Steam/DS4Windows/DSX, then run tools/test_dualsense.py") from e
                time.sleep(0.5)
        self.ds.light.setColorI(0, 80, 255)
        self._prev = {}
        self._last_out = 0.0
        self.render(0.0, 0.0)
        con = getattr(self.ds, "conType", None)
        print(f"[dualsense] connected ({getattr(con, 'name', con)})")

    def _edge(self, key: str, now: bool) -> bool:
        was = self._prev.get(key, False)
        self._prev[key] = now
        return now and not was

    def raw(self):
        """Raw state for tests and logging."""
        s = self.ds.state
        return dict(LX=s.LX, LY=s.LY, RX=s.RX, RY=s.RY, L2=s.L2_value, R2=s.R2_value,
                    options=s.options, circle=s.circle, cross=s.cross, square=s.square, triangle=s.triangle)

    def read(self) -> OperatorInput:
        s, c = self.ds.state, self.cfg
        return OperatorInput(
            vx=_axis(s.LX, c.deadzone) * c.v_max,
            vy=-_axis(s.LY, c.deadzone) * c.v_max,          # stick up = +y
            vh=-_axis(s.RY, c.deadzone) * c.v_height,       # right stick up = raise the setpoint
            push=s.R2_value / 255.0,
            reset=self._edge("options", bool(s.options)),
            end=self._edge("circle", bool(s.circle)),
            view=self._edge("triangle", bool(s.triangle)),
        )

    def render(self, a_vib: float, a_trig: float) -> None:
        now = time.perf_counter()
        dt = now - self._last_out
        on = self.haptics_on and (a_vib > 0 or a_trig > 0)
        if dt < 1.0 / self.cfg.rate_hz and (on or not self._on):     # rate limit, but never drop a switch-off
            return
        self._last_out, self._on = now, on
        if not self.haptics_on:
            a_vib = a_trig = 0.0
        a_vib, a_trig = min(1.0, max(0.0, a_vib)), min(1.0, max(0.0, a_trig))
        if self.pattern:                                       # optional pattern: zones by feedback force
            left, right = self.pattern.step(self.cfg.f_trig_max * a_trig, min(dt, 0.1))
        else:
            left, right = int(255 * a_vib), int(160 * a_vib)   # amplitude only: heavy motor full, light motor softer
        self.ds.setLeftMotor(left)                             # low-frequency motor
        self.ds.setRightMotor(right)                           # high-frequency motor
        tr = self.ds.triggerR
        if a_trig > 0.01:
            tr.setMode(self.TriggerModes.Rigid)                # continuous resistance
            tr.setForce(0, 0)                                  # from the start of the travel
            tr.setForce(1, int(255 * a_trig))                  # strength
        else:
            tr.setMode(self.TriggerModes.Off)

    def close(self) -> None:
        try:
            self._last_out = 0.0
            self.haptics_on = False
            self.render(0.0, 0.0)
            self.ds.light.setColorI(0, 0, 40)
            time.sleep(0.1)                                    # let the report thread send it
            self.ds.close()
        except Exception:
            pass
