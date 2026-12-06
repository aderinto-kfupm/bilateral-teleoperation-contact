"""Generic gamepad check (Xbox-style / 8BitDo in X-input mode): inputs, rumble and the vibration pattern. No simulation.

    python tools/check_gamepad.py            # all three steps
    python tools/check_gamepad.py --step 3   # only the pattern step

1. inputs : move both sticks, pull RT and press Start / B / Y; the values are printed (10 s)
2. rumble : low, medium, strong vibration (3 s)
3. pattern: the optional vibration pattern while a fake feedback force ramps 0 -> 28 N in 14 s:
            steady buzz below 10 N, pulses that speed up to 20 N, then both motors alternating (14 s)
B skips to the next step. This pad has no trigger resistance: that part is only on the DualSense.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from bteleop.config import HapticConfig  # noqa: E402
from bteleop.devices.gamepad import BTN, Gamepad  # noqa: E402
from bteleop.devices.vib_pattern import VibPattern  # noqa: E402


def run(label, seconds, pad, body):
    print(f"\n=== {label} ===")
    t0 = time.time()
    while time.time() - t0 < seconds:
        if pad.raw().get("buttons", 0) & BTN["b"]:
            print("\n  (skipped)")
            time.sleep(0.4)
            break
        body(time.time() - t0)
        time.sleep(0.02)
    pad._last_out = 0.0
    pad.render(0.0, 0.0)
    time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", type=int, default=0, help="run only this step (1-3)")
    a = ap.parse_args()
    pad = Gamepad(HapticConfig())
    last = [0.0]

    def inputs(t):
        if t - last[0] > 0.1:
            last[0] = t
            r = pad.raw()
            btn = " ".join(k for k, m in (("start", BTN["start"]), ("B", BTN["b"]), ("Y", BTN["y"])) if r.get("buttons", 0) & m)
            print(f"\r  LX={r['lx']:+6d} LY={r['ly']:+6d}  RX={r['rx']:+6d} RY={r['ry']:+6d}  LT={r['lt']:3d} RT={r['rt']:3d}  {btn:<12s}", end="")

    def rumble(t):
        pad._last_out = 0.0
        pad.render(0.3 if t < 1 else 0.6 if t < 2 else 1.0, 0.0)

    def pattern(t):
        f = 28.0 * t / 14.0
        if pad.pattern is None:
            pad.pattern = VibPattern(pad.cfg)
        pad._last_out = 0.0
        pad.render(min(1.0, f / 20.0), min(1.0, f / 30.0))
        if t - last[0] > 0.25:
            last[0] = t
            zone = "steady" if f < 10 else "pulses" if f < 20 else "WARNING (both motors)"
            print(f"\r  fake force {f:5.1f} N  -> {zone:<24s}", end="")

    steps = [("1. inputs: move sticks, pull RT, press Start / B / Y", 10, inputs),
             ("2. rumble: low -> medium -> strong", 3, rumble),
             ("3. vibration pattern: steady -> pulses -> warning", 14, pattern)]
    try:
        for i, (label, sec, fn) in enumerate(steps, 1):
            if a.step in (0, i):
                last[0] = 0.0
                run(label, sec, pad, fn)
    finally:
        pad.pattern = None
        pad.close()
    print("\nDone. If every step behaved as described, the gamepad path is ready (testing only: no trigger resistance).")


if __name__ == "__main__":
    main()
