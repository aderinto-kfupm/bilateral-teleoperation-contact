"""All tunable parameters in one place.

Equation numbers refer to our Phase 2 report, which follows Pagliara et al. (IEEE CASE 2024).
Units are SI (m, s, N, kg) unless a name says otherwise.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class SimConfig:
    dt: float = 1 / 240               # physics and control period [s]
    solver_iterations: int = 100
    servo_gain: float = 0.1           # PyBullet joint position-servo gain (0.1 = PyBullet default)
    probe_radius: float = 0.010       # spherical probe [m]
    tool_offset: float = 0.13         # probe centre along the hand z-axis [m]
    probe_mass: float = 0.05          # [kg]; its weight is removed by the observer tare
    surface_stiffness: float = 1.0e4  # per body; probe and surface springs in series -> Ke = 5000 N/m
    friction: float = 0.3             # Coulomb coefficient between probe and surface
    surface: str = "plate"            # plate | slope | cylinder | dome | wall  (sim/surfaces.py)
    scenery: bool = True              # visual-only scenery and START/FINISH markers (sim/decor.py); no effect on any result
    q_home: tuple = (0.0, -0.5, 0.0, -2.4, 0.0, 1.9, 0.785)


@dataclass
class TaskConfig:
    start_height: float = 0.030       # probe starts this far from the surface, above the path start [m]
    settle_s: float = 2.0             # time to servo to the start pose before the trial (and to tare) [s]
    f_fail: float = 20.0              # damage limit on the normal force [N]
    loss_fail_s: float = 1.0          # longest allowed contact gap after first contact [s]
    coverage_min: float = 0.90        # fraction of 20 path segments touched in contact and on the path
    path_tol: float = 0.020           # a segment counts as covered only within this distance of the path [m]
    timeout_s: float = 40.0           # human trials (wall letters: 90 s); scripted runs use their own


@dataclass
class ObserverConfig:
    """Generalized-momentum observer: external joint torques from motor torques (De Luca)."""
    k_o: float = 60.0                 # observer gain [1/s]; bandwidth of tau_ext estimate
    tare_s: float = 0.5               # free-space window used to remove tool weight and model bias [s]
    contact_thr: float = 0.5          # |f_n| above which the probe counts as in contact [N]


@dataclass
class ControlConfig:
    # Cartesian admittance, Eq. (5): Md p~'' + KD p~' + KP p~ = -(f_d - f_e)
    Md: float = 2.0                   # [kg]
    KD: float = 110.0                 # [N s/m]
    KP: float = 1500.0                # [N/m]
    Ke: float = 5000.0                # environment stiffness estimate, Eq. (9) [N/m]
    # Reference saturation, Eqs. (10)-(11)
    f_th: float = 10.0                # threshold [N]
    rest_correction: bool = True      # add f_n/Ke to the rest estimate so f settles at f_th
    # Virtualized feedback, Eq. (12)
    Kh: float = 1500.0                # [N/m]
    Dh: float = 25.0                  # [N s/m]
    ma_window: int = 8                # moving-average samples, Eq. (3)
    # Force tracking (curved-surface extension)
    f_des: float = 5.0                # [N]
    k_force: float = 0.004            # integral gain on the force error [m/s per N]
    # Guidance virtual fixture (path-guidance extension, shared control)
    guide_c: float = 0.2              # gain on the sideways stick velocity (1 = free, 0 = hard fixture)
    guide_k: float = 3.0              # pull back onto the path [1/s]
    guide_preview: float = 0.010      # fixture direction = towards the path point this far ahead [m] (corners)


@dataclass
class HapticConfig:
    """DualSense mapping. a_vib and a_trig are in [0, 1], Eq. (16)."""
    screen_stick: bool = True         # left stick follows the main window's camera: right = screen right, up = away/up on screen
                                      # (False: the surface's scene axes, as in the first version)
    v_max: float = 0.06               # left stick full deflection -> tangential speed [m/s]
    v_height: float = 0.03            # right stick full deflection -> height speed [m/s]
    push_depth: float = 0.020         # R2 fully pressed -> reference this far below the height setpoint [m]
    deadzone: float = 0.08
    f_vib_max: float = 20.0           # feedback force giving full vibration [N]
    f_trig_max: float = 30.0          # feedback force giving full R2 resistance [N] (= Kh * push_depth)
    rate_hz: float = 60.0             # output report rate to the pad
    # Vibration pattern (devices/vib_pattern.py): soft hum -> thumps -> solid buzz. Off in this bare config; the
    # run, study and practice scripts switch it on unless --no-vib-pattern is given.
    vib_pattern: bool = False
    f_vib_min: float = 0.5            # below this feedback force the rumble is off [N]
    f_pulse: float = 10.0             # thumps start here (= saturation threshold) [N]
    f_warn: float = 20.0              # solid two-motor buzz starts here (= failure limit) [N]
    hum: int = 130                    # light-motor strength while touching, 0..255
    pulse_hz: float = 2.0             # thumps per second [Hz]
    pulse_on: float = 0.4             # fraction of each period the heavy motor runs (0.4 at 2 Hz = 200 ms)


@dataclass
class Config:
    sim: SimConfig = field(default_factory=SimConfig)
    task: TaskConfig = field(default_factory=TaskConfig)
    obs: ObserverConfig = field(default_factory=ObserverConfig)
    ctrl: ControlConfig = field(default_factory=ControlConfig)
    haptic: HapticConfig = field(default_factory=HapticConfig)

    @property
    def Keq(self) -> float:
        """Eq. (9): admittance and environment springs in series."""
        return self.ctrl.KP * self.ctrl.Ke / (self.ctrl.KP + self.ctrl.Ke)


def unit(v, fallback=(0.0, 0.0, 1.0)):
    n = float(np.linalg.norm(v))
    return np.asarray(v, float) / n if n > 1e-9 else np.asarray(fallback, float)
