"""Generic XInput gamepad (Xbox-style pads, an 8BitDo in X-input mode, ...) for TESTING the software without a DualSense.
Windows only; reads the pad through the XInput DLL, so nothing needs installing.

Same mapping as the DualSense:  left stick -> tangential velocity, right stick (vertical) -> height set-point,
right trigger (RT) -> push depth.   Start = reset (the DualSense's Options), B = end (Circle), Y = camera view (Triangle).
Output: the two rumble motors follow a_vib exactly as on the DualSense (--vib-pattern works too). There is NO trigger
resistance, so a_trig is ignored: participants would feel less than the design intends, so use this to test the program,
not to collect study data (the launcher saves such sessions in results_test/).
"""
import ctypes
import sys
import time

from .base import Device, OperatorInput
from .vib_pattern import VibPattern

BTN = dict(start=0x0010, y=0x8000, b=0x2000)


class _Gamepad(ctypes.Structure):
    _fields_ = [("wButtons", ctypes.c_ushort), ("bLeftTrigger", ctypes.c_ubyte), ("bRightTrigger", ctypes.c_ubyte),
                ("sThumbLX", ctypes.c_short), ("sThumbLY", ctypes.c_short),
                ("sThumbRX", ctypes.c_short), ("sThumbRY", ctypes.c_short)]


class _State(ctypes.Structure):
    _fields_ = [("dwPacketNumber", ctypes.c_uint32), ("Gamepad", _Gamepad)]


class _Vibration(ctypes.Structure):
    _fields_ = [("wLeftMotorSpeed", ctypes.c_ushort), ("wRightMotorSpeed", ctypes.c_ushort)]


class XInput:
    """The XInput DLL: state(slot) -> dict or None (not connected), rumble(slot, left, right) with 0..65535."""

    def __init__(self):
        if not sys.platform.startswith("win"):
            raise RuntimeError("the generic gamepad uses Windows' XInput; on this system use the DualSense or the keyboard")
        for dll in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
            try:
                self.lib = ctypes.WinDLL(dll)
                return
            except OSError:
                continue
        raise RuntimeError("the XInput library was not found")

    def state(self, slot):
        s = _State()
        if self.lib.XInputGetState(slot, ctypes.byref(s)) != 0:
            return None
        g = s.Gamepad
        return dict(buttons=g.wButtons, lt=g.bLeftTrigger, rt=g.bRightTrigger,
                    lx=g.sThumbLX, ly=g.sThumbLY, rx=g.sThumbRX, ry=g.sThumbRY)

    def rumble(self, slot, left, right):
        self.lib.XInputSetState(slot, ctypes.byref(_Vibration(left, right)))


def _axis(v: float, deadzone: float) -> float:
    v = max(-1.0, min(1.0, v))
    if abs(v) < deadzone:
        return 0.0
    return (abs(v) - deadzone) / (1 - deadzone) * (1 if v > 0 else -1)


class Gamepad(Device):
    name = "gamepad"
    _on = False                          # the last report sent had a motor running

    def __init__(self, haptic_cfg, haptics_on: bool = True, wait_s: float = 10.0, backend=None):
        self.cfg, self.haptics_on = haptic_cfg, haptics_on
        self.pattern = VibPattern(haptic_cfg) if haptic_cfg.vib_pattern else None
        try:
            self.xi = backend or XInput()
        except RuntimeError as e:
            raise SystemExit(f"[gamepad] {e}") from e
        t0 = time.time()
        while True:
            self.slot = next((i for i in range(4) if self.xi.state(i) is not None), None)
            if self.slot is not None:
                break
            if time.time() - t0 > wait_s:
                raise SystemExit("[gamepad] no XInput controller found. Connect the pad, wake it with a button press and, if it "
                                 "has a mode switch (8BitDo), set it to X-input; then check it with tools/check_gamepad.py")
            time.sleep(0.5)
        self._prev, self._last_out = {}, 0.0
        print(f"[gamepad] connected (XInput slot {self.slot}). No trigger resistance: for testing, not for study data")

    def _edge(self, key: str, now: bool) -> bool:
        was = self._prev.get(key, False)
        self._prev[key] = now
        return now and not was

    def raw(self):
        return self.xi.state(self.slot) or {}

    def read(self) -> OperatorInput:
        s, c = self.raw(), self.cfg
        b = s.get("buttons", 0)
        return OperatorInput(
            vx=_axis(s.get("lx", 0) / 32767.0, c.deadzone) * c.v_max,
            vy=_axis(s.get("ly", 0) / 32767.0, c.deadzone) * c.v_max,        # XInput: stick up is positive
            vh=_axis(s.get("ry", 0) / 32767.0, c.deadzone) * c.v_height,     # right stick up = raise the setpoint
            push=s.get("rt", 0) / 255.0,
            reset=self._edge("start", bool(b & BTN["start"])),
            end=self._edge("b", bool(b & BTN["b"])),
            view=self._edge("y", bool(b & BTN["y"])),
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
        if self.pattern:
            left, right = self.pattern.step(self.cfg.f_trig_max * a_trig, min(dt, 0.1))
        else:
            left, right = int(255 * a_vib), int(160 * a_vib)
        self.xi.rumble(self.slot, left * 257, right * 257)               # 0..255 -> 0..65535

    def close(self) -> None:
        try:
            self.xi.rumble(self.slot, 0, 0)
        except Exception:
            pass
