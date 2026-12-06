"""Optional vibration pattern for the DualSense rumble motors (off by default; enable with --vib-pattern).

The pad only takes an intensity (0-255) for each of its two motors, and we send it at 60 Hz, so a "pattern" is the
intensities switched in time (slow, clear pulses; nothing finer than about 8 Hz). Three zones by feedback force f,
so that pressing harder is felt as a different vibration, not only a stronger one:

  f < f_vib_min          silence
  f_vib_min .. f_pulse   steady buzz on the heavy (left) motor, strength = f / f_vib_max
  f_pulse .. f_warn      pulses on the heavy motor, 2 -> 6 Hz as f rises (pulse strength = f / f_vib_max)
  f >= f_warn            warning: both motors alternate at 8 Hz (left, right, left, ...) at full strength

f_pulse is the saturation threshold (10 N) and f_warn the failure limit (20 N). The pattern lives in the device
layer: the logged cue a_vib is still the plain amplitude map, so cue-variation metrics (H1) are not affected, and every
condition that has a cue (A, B, C, X, ...) uses the same map. The zone and rates are knobs in HapticConfig: they need
a feel-test on the real pad (the motors take about 30-50 ms to spin up).
"""


class VibPattern:
    def __init__(self, cfg):
        self.c, self.phase = cfg, 0.0

    def step(self, f: float, dt: float):
        """Motor intensities (left, right) in 0..255 for feedback force f [N] after dt [s]."""
        c = self.c
        if f < c.f_vib_min:
            return 0, 0
        a = min(1.0, f / c.f_vib_max)
        if f < c.f_pulse:
            return int(255 * a), 0
        if f < c.f_warn:
            rate = c.pulse_hz + (c.pulse_hz_max - c.pulse_hz) * (f - c.f_pulse) / (c.f_warn - c.f_pulse)
            self.phase = (self.phase + rate * dt) % 1.0
            return (int(255 * a) if self.phase < 0.5 else 0), 0
        self.phase = (self.phase + c.warn_hz * dt) % 1.0
        return (255, 0) if self.phase < 0.5 else (0, 255)
