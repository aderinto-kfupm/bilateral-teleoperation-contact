"""Vibration pattern for the pad's rumble motors (on by default in the scripts; --no-vib-pattern turns it off).

The pad only takes an intensity (0-255) for each of its two motors, so a "pattern" is the intensities switched in time.
Gamepads such as the 8BitDo have spinning-weight motors that take 30-100 ms to start and stop, so the three zones differ
in which motor runs and in slow rhythm, not in fast pulse rates (an earlier 2-8 Hz version could not be told apart):

  f < f_vib_min          silence
  f_vib_min .. f_pulse   touching: soft steady hum on the light (right) motor
  f_pulse .. f_warn      pressing hard: strong thumps on the heavy (left) motor, 2 per second
  f >= f_warn            too hard: both motors at full strength, without a break

f is the feedback force; f_pulse is the saturation threshold (10 N) and f_warn the failure limit (20 N). The pattern lives
in the device layer: the logged cue a_vib is still the plain amplitude map, so cue-variation metrics (H1) are not
affected, and every condition that has a cue (A, B, C, X, ...) uses the same map. The knobs are in HapticConfig.
"""


class VibPattern:
    def __init__(self, cfg):
        self.c, self.phase = cfg, 0.0

    def step(self, f: float, dt: float):
        """Motor intensities (left, right) in 0..255 for feedback force f [N] after dt [s]."""
        c = self.c
        if f < c.f_pulse or f >= c.f_warn:
            self.phase = 0.0                                   # so that the next thump starts at once
            if f < c.f_vib_min:
                return 0, 0
            return (0, c.hum) if f < c.f_pulse else (255, 255)
        thump = self.phase < c.pulse_on
        self.phase = (self.phase + c.pulse_hz * dt) % 1.0
        return (255, 0) if thump else (0, 0)
