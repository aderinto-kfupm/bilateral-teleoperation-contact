"""Generic XInput gamepad: mapping, button edges and rumble, against a fake XInput backend (no pad needed)."""
import pytest

from bteleop.config import HapticConfig
from bteleop.devices import gamepad
from bteleop.devices.gamepad import BTN, Gamepad


class FakeXInput:
    def __init__(self, **state):
        self.s = dict(buttons=0, lt=0, rt=0, lx=0, ly=0, rx=0, ry=0)
        self.s.update(state)
        self.connected, self.rumbles = True, []

    def state(self, slot):
        return dict(self.s) if self.connected and slot == 1 else None          # the pad sits in slot 1

    def rumble(self, slot, left, right):
        self.rumbles.append((slot, left, right))


def pad(**state):
    return Gamepad(HapticConfig(), backend=FakeXInput(**state), wait_s=0.1)


def test_finds_the_pad_in_any_slot_and_fails_clearly_without_one():
    assert pad().slot == 1
    fake = FakeXInput()
    fake.connected = False
    with pytest.raises(SystemExit, match="no XInput controller"):
        Gamepad(HapticConfig(), backend=fake, wait_s=0.1)


def test_sticks_trigger_and_deadzone():
    c = HapticConfig()
    u = pad(lx=32767, ly=32767, ry=-32767, rt=255).read()
    assert u.vx == pytest.approx(c.v_max) and u.vy == pytest.approx(c.v_max)    # right and up are positive
    assert u.vh == pytest.approx(-c.v_height)                                    # right stick down lowers the setpoint
    assert u.push == pytest.approx(1.0)
    still = pad(lx=int(0.05 * 32767), ly=-int(0.05 * 32767), rt=0).read()
    assert still.vx == 0 and still.vy == 0 and still.push == 0                   # inside the dead zone


def test_buttons_fire_once_per_press():
    g = pad()
    g.xi.s["buttons"] = BTN["start"] | BTN["b"]
    first, second = g.read(), g.read()
    assert first.reset and first.end and not first.view
    assert not second.reset and not second.end                                   # held, not repeated
    g.xi.s["buttons"] = BTN["y"]
    assert g.read().view


def test_switch_off_is_never_dropped_by_the_rate_limit():
    g = pad()
    g.render(1.0, 1.0)
    g.render(0.0, 0.0)                                                           # trial end, a few ms later
    assert g.xi.rumbles[-1] == (1, 0, 0)


def test_rumble_follows_a_vib_like_the_dualsense_and_stops_on_close(monkeypatch):
    t = [0.0]
    monkeypatch.setattr(gamepad, "time", type("T", (), {"perf_counter": staticmethod(lambda: t[0]), "sleep": staticmethod(lambda s: None),
                                                         "time": staticmethod(lambda: t[0])}))
    g = pad()
    t[0] += 0.1
    g.render(0.6, 0.0)
    assert g.xi.rumbles[-1] == (1, int(255 * 0.6) * 257, int(160 * 0.6) * 257)
    g.haptics_on = False
    t[0] += 0.1
    g.render(1.0, 1.0)
    assert g.xi.rumbles[-1] == (1, 0, 0)
    g.close()
    assert g.xi.rumbles[-1] == (1, 0, 0)
