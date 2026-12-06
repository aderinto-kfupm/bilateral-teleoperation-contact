"""DualSense hardware check: inputs, rumble and R2 resistance. No simulation needed.

    python tools/test_dualsense.py            # all five steps
    python tools/test_dualsense.py --step 5   # only the vibration-pattern step

1. inputs   : move both sticks, press R2 and the buttons; values are printed (10 s)
2. rumble   : low, medium, strong vibration (3 s)
3. R2 force : press and hold R2; resistance steps 0 -> 25 -> 50 -> 75 -> 100 % (10 s)
4. spring   : R2 resistance grows with how far you press it, the same idea as the
              simulation's feedback (the more you push, the stiffer it gets) (15 s)
5. pattern  : the optional vibration pattern (--vib-pattern) while a fake feedback force ramps 0 -> 28 N in 14 s:
              steady buzz below 10 N, pulses that speed up to 20 N, then both motors alternating (14 s)
Press Circle at any time to skip to the next step.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from bteleop.config import HapticConfig  # noqa: E402
from bteleop.devices.dualsense import DualSense  # noqa: E402
from bteleop.devices.vib_pattern import VibPattern  # noqa: E402


def run(label, seconds, pad, body):
    print(f"\n=== {label} ===")
    t0 = time.time()
    while time.time() - t0 < seconds:
        if pad.read().end:
            print("  (skipped)")
            break
        body(time.time() - t0)
        time.sleep(0.02)
    pad.render(0.0, 0.0)
    time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", type=int, default=0, help="run only this step (1-5)")
    a = ap.parse_args()
    pad = DualSense(HapticConfig())
    last = [0.0]

    def inputs(t):
        if t - last[0] > 0.1:
            last[0] = t
            r = pad.raw()
            btn = " ".join(k for k in ("cross", "circle", "square", "triangle", "options") if r[k])
            print(f"\r  LX={r['LX']:+4d} LY={r['LY']:+4d}  RX={r['RX']:+4d} RY={r['RY']:+4d}  "
                  f"L2={r['L2']:3d} R2={r['R2']:3d}  {btn:<30s}", end="")

    def rumble(t):
        pad._last_out = 0.0
        pad.render(0.3 if t < 1 else 0.6 if t < 2 else 1.0, 0.0)

    def r2_steps(t):
        lvl = min(4, int(t / 2)) / 4
        pad._last_out = 0.0
        pad.render(0.0, lvl)
        if t - last[0] > 0.25:
            last[0] = t
            print(f"\r  resistance {100 * lvl:5.0f} %   R2 travel {pad.raw()['R2']:3d}/255", end="")

    def spring(t):
        travel = pad.raw()["R2"] / 255.0
        pad._last_out = 0.0
        pad.render(0.4 * travel, travel)
        if t - last[0] > 0.1:
            last[0] = t
            print(f"\r  R2 travel {100 * travel:5.1f} %  -> resistance {100 * travel:5.1f} %", end="")

    def pattern(t):
        f = 28.0 * t / 14.0                                    # fake feedback force [N]
        if pad.pattern is None:
            pad.pattern = VibPattern(pad.cfg)
        pad._last_out = 0.0
        pad.render(min(1.0, f / 20.0), min(1.0, f / 30.0))
        if t - last[0] > 0.25:
            last[0] = t
            zone = "steady" if f < 10 else "pulses" if f < 20 else "WARNING (both motors)"
            print(f"\r  fake force {f:5.1f} N  -> {zone:<24s}", end="")

    steps = [("1. inputs: move sticks, press R2 and buttons", 10, inputs),
             ("2. rumble: low -> medium -> strong", 3, rumble),
             ("3. R2 resistance steps: press and hold R2", 10, r2_steps),
             ("4. virtual spring on R2: press slowly", 15, spring),
             ("5. vibration pattern: steady -> pulses -> warning", 14, pattern)]
    try:
        for i, (label, sec, fn) in enumerate(steps, 1):
            if a.step in (0, i):
                last[0] = 0.0
                run(label, sec, pad, fn)
    finally:
        pad.pattern = None
        pad.close()
    print("\nDone. If every step behaved as described, the DualSense path is ready.")


if __name__ == "__main__":
    main()
