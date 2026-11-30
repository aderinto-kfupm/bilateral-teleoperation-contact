"""Experimental conditions = method (controller + cues) x surface (sim/surfaces.py)."""
from ..control.controller import Mode

METHODS = {
    # name: (controller mode, haptic cues rendered on the pad)
    "baseline": (Mode(admittance=False, feedback="none"), False),
    "A": (Mode(feedback="measured"), True),
    "B": (Mode(feedback="virtual"), True),
    "C": (Mode(feedback="virtual", saturation=True), True),
    # extension: C + force tracking at f_des along a normal from one of three sources
    "X": (Mode(feedback="virtual", saturation=True, force_track=True, normal="est"), True),
    "Xfixed": (Mode(feedback="virtual", saturation=True, force_track=True, normal="fixed"), True),
    "Xoracle": (Mode(feedback="virtual", saturation=True, force_track=True, normal="oracle"), True),
    # extension: X + guidance virtual fixture toward the path (shared control)
    "Xguide": (Mode(feedback="virtual", saturation=True, force_track=True, normal="est", guide=True), True),
}
SCENARIOS = METHODS                     # backwards-compatible name
PAPER = ["baseline", "A", "B", "C"]
EXTENSION = ["X", "Xfixed", "Xoracle", "Xguide"]

DESCRIPTION = {
    "baseline": "position teleop, no admittance, no cue (visual only)",
    "A": "admittance; cues from the measured force",
    "B": "admittance; cues from the virtual force f_h",
    "C": "B + reference saturation (paper method)",
    "X": "C + force tracking (5 N) along the estimated normal",
    "Xfixed": "as X with the surface's nominal normal",
    "Xoracle": "as X with the true normal",
    "Xguide": "X + guidance virtual fixture: sideways stick motion damped and pulled back onto the path",
}
