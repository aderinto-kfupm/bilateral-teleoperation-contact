"""What every operator device delivers each control step, and what it can render back."""
from dataclasses import dataclass


@dataclass
class OperatorInput:
    vx: float = 0.0         # tangential velocity command along x [m/s]
    vy: float = 0.0         # tangential velocity command along y [m/s]
    vh: float = 0.0         # height setpoint rate, + = away from the surface [m/s]
    push: float = 0.0       # R2 travel in [0, 1]: commanded depth below the height setpoint
    reset: bool = False     # restart the trial (Options / R)
    end: bool = False       # end the trial and save it (Circle / Q)
    view: bool = False      # cycle the camera view (Triangle / V)


class Device:
    """Interface: read() once per control step, render() the two haptic cues in [0, 1]."""

    name = "device"

    def read(self) -> OperatorInput:
        raise NotImplementedError

    def render(self, a_vib: float, a_trig: float) -> None:
        pass

    def close(self) -> None:
        pass
