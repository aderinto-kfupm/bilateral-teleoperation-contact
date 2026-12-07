"""Optional vibration pattern: zones by feedback force, rising pulse rate, and the render path (stub pad, no hardware)."""
from types import SimpleNamespace

from bteleop.config import HapticConfig
from bteleop.devices import dualsense
from bteleop.devices.vib_pattern import VibPattern


def run(f, seconds=2.0, hz=60):
    p, dt = VibPattern(HapticConfig()), 1.0 / hz
    return [p.step(f, dt) for _ in range(int(seconds * hz))]


def pulses(out):
    on = [left > 0 for left, _ in out]
    return sum(1 for a, b in zip(on, on[1:]) if b and not a)           # rising edges


def test_silent_below_dead_band_and_soft_hum_when_touching():
    assert set(run(0.2)) == {(0, 0)}
    assert set(run(5.0)) == {(0, HapticConfig().hum)}                   # one steady value, light motor only


def test_slow_thumps_when_pressing_hard():
    for f in (12.0, 19.0):
        out = run(f)
        assert set(out) == {(255, 0), (0, 0)}                           # heavy motor, full or off
        assert out[0] == (255, 0)                                       # felt at once on entering the zone
        assert pulses(out) in (3, 4)                                    # about 2 per second: slow motors can follow
        on = "".join("1" if left else "0" for left, _ in out)
        assert min(len(s) for s in on.split("0") if s) >= 9             # each thump lasts at least 150 ms


def test_solid_full_strength_when_too_hard():
    assert set(run(25.0)) == {(255, 255)}


def test_outputs_are_valid_motor_bytes_over_a_force_sweep():
    p = VibPattern(HapticConfig())
    for k in range(600):
        left, right = p.step(30.0 * k / 600, 1 / 60)
        assert isinstance(left, int) and isinstance(right, int) and 0 <= left <= 255 and 0 <= right <= 255


class FakeDS:
    def __init__(self):
        self.motors, self.triggerR = [], SimpleNamespace(setMode=lambda *a: None, setForce=lambda *a: None)

    def setLeftMotor(self, v):
        self.motors.append([v, None])

    def setRightMotor(self, v):
        self.motors[-1][1] = v


def make_pad(monkeypatch, pattern):
    t = [0.0]
    monkeypatch.setattr(dualsense, "time", SimpleNamespace(perf_counter=lambda: t[0], sleep=lambda s: None))
    pad = object.__new__(dualsense.DualSense)
    cfg = HapticConfig(vib_pattern=pattern)
    pad.cfg, pad.haptics_on, pad.ds, pad._last_out = cfg, True, FakeDS(), 0.0
    pad.TriggerModes, pad.pattern = SimpleNamespace(Rigid=1, Off=0), VibPattern(cfg) if pattern else None
    return pad, t


def drive(pad, t, f, seconds=1.0):
    for _ in range(int(seconds * 60)):
        t[0] += 1 / 60
        pad.render(min(1.0, f / 20.0), min(1.0, f / 30.0))
    return pad.ds.motors


def test_render_without_pattern_is_the_old_amplitude_map(monkeypatch):
    pad, t = make_pad(monkeypatch, pattern=False)
    motors = drive(pad, t, 12.0)
    assert {tuple(m) for m in motors} == {(int(255 * 0.6), int(160 * 0.6))}   # steady, both motors


def test_render_with_pattern_pulses_and_warns(monkeypatch):
    pad, t = make_pad(monkeypatch, pattern=True)
    assert {left > 0 for left, _ in drive(pad, t, 15.0)} == {True, False}      # pulsing
    pad2, t2 = make_pad(monkeypatch, pattern=True)
    assert {tuple(m) for m in drive(pad2, t2, 25.0)} == {(255, 255)}
