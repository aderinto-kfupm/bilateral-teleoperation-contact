# bteleop: safe haptic teleoperation of a Franka for surface inspection

Clean re-implementation (SCE571 Robot Dynamics and Control, KFUPM) of Pagliara *et al.*, "Safe haptic
teleoperations of admittance controlled robots with virtualization of the force feedback", IEEE CASE 2024,
with a PS5 DualSense as the haptic device and a Franka Panda simulated in PyBullet.

Authors: Sharfiden Hassen Yusuf, Mohamed Mohamedahmed, Alagie Madi Ceesay, Abdurrahman Aderinto.

## What it does

A human slides a probe along a path on a surface and must keep **contact** while the true normal force stays
**below 20 N**. Five surfaces (`--surface`):

| Surface | Shape | Path | Probe |
|---|---|---|---|
| plate | flat, horizontal | 20 cm straight line | points down |
| slope | flat, tilted 20 deg | 20 cm straight line | perpendicular to the board |
| cylinder | convex, radius 30 cm | 20 cm over the crown | points down |
| dome | spherical cap, radius 20 cm | circle of radius 6 cm (36 cm), the normal turns all the way round | points down |
| wall | vertical board facing the robot | the letters **ACG**, written sideways as on a blackboard (82 cm) | 60 deg down into the board (chalk-like) |

```
 DualSense                                   Robot side (PyBullet Franka)
 left stick  -> v_t ─┐
 right stick -> height├─> p_raw -> moving avg -> p_h -> saturation -> p_d -> admittance -> p_c -> IK -> q_cmd
 R2 travel   -> push ─┘   (Eq. 3)              (Eqs. 10-11)           (Eqs. 5-7)
                                                     ^                      ^
 R2 resistance <- a_trig ─┐                          │ f_n                  │ f_e
 rumble        <- a_vib  ─┴─ cue map (16) <- f_h = K_h (p_h - p_c) + D_h p~'   (Eq. 12)
                                                     │
                     f_e from joint torques: momentum observer  ->  W = (J^T)^+ tau_ext
```

| Paper (Touch + UR10 + FT150) | Here |
|---|---|
| stylus position, 1:1 | left stick = tangential velocity; right stick = height; **R2 travel = push depth** (position-like) |
| 3-DoF force rendering | **R2 adaptive-trigger resistance** (normal axis) + rumble (vibrotactile) |
| wrist force/torque sensor | **force estimated from joint torques** (generalized-momentum observer), as on a real Franka |
| UR10 position control | Franka joint position control + DLS IK at 240 Hz |

## Install (Windows, Anaconda Prompt)

```bat
conda create -y -n bteleop python=3.12 pip
conda activate bteleop
conda install -y -c conda-forge "pybullet=3.25"
pip install matplotlib pydualsense==0.7.5 pytest opencv-python
cd <this folder>
pip install -e .
python -m pytest -q
```

The last line should print `20 passed`. conda-forge's PyBullet is built for NumPy 2 and installs it: **do not pin
`numpy==1.26`** in this environment. `pydualsense` ships `hidapi.dll`, so nothing else is needed.
Linux/macOS: `python3 -m venv .venv`, `pip install -r requirements.txt`, `pip install -e .`; for the pad also
`libhidapi` and the udev rule from the pydualsense documentation.

## DualSense hardware check

Connect the pad (USB-C or Bluetooth) and close Steam, DS4Windows and DSX (also from the tray), then:

```bat
python tools\test_dualsense.py
```

| Step | What you do | What should happen |
|---|---|---|
| 1 inputs (10 s) | move both sticks, press R2 and the buttons | `LX/LY/RX/RY` about -128..+127, `R2` 0..255, button names |
| 2 rumble (3 s) | hold the pad | low, medium, strong vibration |
| 3 R2 steps (10 s) | press and hold R2 | resistance 0, 25, 50, 75, 100 % every 2 s |
| 4 spring (15 s) | press R2 slowly | the deeper you press, the stiffer it gets |

Circle skips a step; `--step N` runs one step only.

## Run

```bat
python -m bteleop.run --scenario C --operator dualsense --gui --participant P01
python -m bteleop.run --scenario C --surface wall --operator dualsense --gui --participant P01   :: write ACG
python -m bteleop.run --scenario all --surface dome --operator scripted   :: every method, headless
python -m bteleop.run --scenario planar --operator reactive
python -m bteleop.run --scenario C --operator scripted --gui --hud        :: watch it, with a text readout
python -m bteleop.run --scenario C --operator scripted --force ideal      :: controller uses the true force
python -m bteleop.run --scenario C --operator keyboard --hud              :: without a pad
```

Each trial writes `results/<participant or time stamp>/<surface>_<method>_<n>.csv` (240 Hz log) and `.png`
(dashboard: true vs estimated force, virtual feedback, saturation, cues, distances along the normal, progress and
path error), and appends to `summary.csv`.

On every surface the left stick follows **the screen** (the main PyBullet window): stick right = the probe moves to the
right on screen, stick up = it moves away from you (up on the vertical board). It reads the window's camera live, so it stays
right if you turn the view with the mouse (`cfg.haptic.screen_stick = False` restores the old scene-fixed axes). The right
stick moves towards/away from the surface, and R2 pushes along the normal. Scripted operators are not affected.
`--timeout N` changes the time limit (default 40 s).

### Camera views: overview + close-up

The main window keeps the original overview (drag with the mouse to rotate, scroll to zoom). Because a
millimetre gap cannot be judged from there, a second camera follows the probe and is shown **at the same time**
as a picture-in-picture:

* `--inset window` (default): its own window at the top right of the screen, kept above PyBullet; drag its
  corner to resize and the image scales with it (`pip install opencv-python` once);
* `--inset panel`: PyBullet's "Synthetic Camera RGB data" pane (fixed image size: enlarging it only adds white);
* `--inset off`: overview only.

By default the close-up window shows **four views in a 2x2 grid**, all following the probe. Every view is built on the
stick frame, so in all of them **stick right moves the probe to the right of the tile and stick up moves it forward**:

| View | Camera | Shows |
|---|---|---|
| side | level with the surface, looking along stick-up | the gap under the probe (surface = thin line; 3 mm is ~6 % of the image) |
| wide | behind and above, farther away | the probe on the surface, like the main window but following the probe |
| top | steeply from above and behind (a straight-down view is blocked by the hand) | where the probe is on the yellow line |
| behind | just behind the probe, looking along stick-up | first-person-like view of the way ahead |

**Triangle** (pad) or **V** (keyboard) cycles: all four -> side -> wide -> top -> behind -> off;
`--view side` etc. starts with one view. The yellow path is a thin visual strip on the surface (no collision), so
it appears in every camera. Every scenario gets the same views, so the comparison stays fair.

### Controls

| Action | DualSense | Keyboard (click the 3D view first) |
|---|---|---|
| slide along the surface | left stick | arrow keys |
| lower / raise the probe (approach) | right stick, vertical | Page Down / Page Up |
| push into the surface | **R2 travel** (full = 20 mm past the setpoint) | S / W = +/-10 % per press |
| feel the push | **R2 resistance** grows with the feedback force | - |
| feel contact | rumble grows with the feedback force | - |
| close-up: all four views -> side -> wide -> top -> behind -> off | Triangle | V |
| reset the trial | Options | R |
| end the trial and save | Circle | Q |

### Vibration pattern (on by default; `--no-vib-pattern` turns it off)

The rumble changes character, not only strength, as the feedback force grows (thresholds are the saturation threshold
10 N and the failure limit 20 N; all values are in `HapticConfig`). With `--no-vib-pattern` it only gets stronger:

| Feedback force | Rumble |
|---|---|
| below 0.5 N | off |
| 0.5 - 10 N | touching: soft steady hum on the light (right) motor |
| 10 - 20 N | pressing hard: strong thumps on the heavy (left) motor, 2 per second |
| above 20 N | too hard: both motors at full strength, without a break |

The pad takes one intensity per motor at 60 Hz, so only slow patterns are possible; the zones and rates need a feel-test
on the real pad (`python tools\test_dualsense.py --step 5` ramps a fake force through all three zones). The pattern is
produced in the device layer: the logged cue `a_vib` is still the amplitude map, so cue-variation metrics are unchanged,
and every condition with a cue uses the same map. Use the same setting for every participant of a study
(the `user-studies/` scripts take the same switch and record it in `session.json`).

### Testing with a generic gamepad (`--operator gamepad`)

Without a DualSense, an Xbox-style pad (an 8BitDo in X-input mode, ...) works on Windows through the XInput DLL, nothing to
install: `python -m bteleop.run --scenario C --operator gamepad --gui`. Same mapping (left stick, right stick vertical,
**RT** = push depth); **Start** = reset, **B** = end, **Y** = camera view; the rumble follows the cue exactly as on the
DualSense (the vibration pattern too). There is **no trigger resistance**, so participants would feel less than the design
intends: use it to test the software, not to collect study data. Check the pad with `python tools\check_gamepad.py`.

### Scenery (`sim/decor.py`)

Each surface is dressed as its user-study scenario, so the scene explains itself: an **aircraft panel** (plate: livery stripes,
rivets), a **pipe with a weld seam** (cylinder: seam ridges, heat-tinted band, flanges), a **pressure-vessel end cap** (dome:
bolted flange, dull band to polish) and a **framed board with a chalk tray** (wall). Every path has a green **START** and a red
**FINISH** flag (the dome ring starts and finishes at the same place), with captions in the GUI. The scenery is visual only
(collision shape -1), so no force or result changes (`tests/test_decor.py` checks this); `cfg.sim.scenery = False` turns it off.

### The task

The probe starts 30 mm above the yellow line. Lower it with the right stick until it touches, press R2 to keep
contact, and follow the line to its end (x = 0.45 to 0.65 m) within 40 s. A trial **passes** if the end is reached
with at least 90 % of the line touched in contact (within 20 mm of the path), the true normal force never exceeds **20 N**, contact is never
lost for more than **1 s**, and no joint reaches its limit.

### Scenarios

| Name | Surface | Controller | Cues (rumble + R2) |
|---|---|---|---|
| baseline | plate | position teleop, no admittance | none (visual only) |
| A | plate | admittance | from the measured force f_n |
| B | plate | admittance | from the virtual force f_h (Eq. 12) |
| C | plate | admittance + reference saturation (paper method) | from f_h |
| Cc | cylinder | as C | from f_h |
| X | cylinder | C + force tracking (5 N) + estimated normal | from f_h |
| Xfixed / Xoracle | cylinder | as X, normal fixed vertical / true | from f_h |
| Xguide | any | X + guidance virtual fixture (shared control): sideways stick motion scaled by 0.2 and pulled back onto the path at 3 /s | from f_h |

### Where the force comes from, and its direction

The controller never reads PyBullet's contact force. A **generalized-momentum observer** (De Luca) estimates the
external joint torques from the motor torques, using the robot model `M(q)`, `C(q, q')`, `g(q)`:

```
r = K_O ( M q' - p(0) - integral( tau_m + C^T q' - g + r ) dt ),     r' = K_O (tau_ext - r),   K_O = 60 1/s
W = (J^T)^+ r    (wrench on the probe, J = 6x7 Jacobian at the probe centre),   f_e = -W[0:3]
```

A tare at the start (arm still, in free space) removes the tool weight. The normal force is `f_n = -n . f_e`, where
the surface normal `n` is vertical (`fixed`), estimated online from the reaction-force direction with its
component along the sliding direction (friction) removed (`est`), or the true one (`oracle`). PyBullet's contact
force is logged only to score the estimate (RMS error 0.14 N on the plate, 0.25 N on the cylinder) and to judge
safety.

### Results with the scripted operator (R2 fully pressed, cues ignored)

| | baseline | A | B | C | Cc | X | Xfixed | Xoracle |
|---|---|---|---|---|---|---|---|---|
| peak f_n [N] | 109.5 | 25.2 | 25.2 | **12.3** | 35.1 | 9.3 | 9.2 | 8.8 |
| mean f_n [N] | 104.7 | 24.4 | 24.4 | **9.8** | 26.1 | 4.9 | 5.3 | 5.0 |
| pass | no | no | no | **yes** | no | yes | yes | yes |

The reactive operator (eases off R2 as the cue grows) passes A, B and C. Cc shows the limit of the planar method
on a curved surface: the saturation level is a fixed height while the surface rises 17 mm along the path. X
(force tracking along the estimated normal) fixes it.

## Simulation studies

```bat
python -m bteleop.studies all        :: ~20 min; or: surfaces | gains | press | estimate | curved | guide
```

Results, figures and tables go to `results/studies/` (`summary.md` collects every table). The figures and tables
from our run are committed in [`docs/studies/`](docs/studies/) ([summary](docs/studies/summary.md)). Main findings
(scripted operator holding R2 fully pressed = 20 mm past the surface, cues ignored, joint-torque force estimate):

| Study | Finding |
|---|---|
| surfaces x methods | baseline 108-171 N, A/B 25-50 N on every surface. C holds ~10 N on plate, slope, wall; on curved surfaces its fixed saturation height fails (cylinder 35 N) or drifts (dome 14 N). X holds 5 N everywhere (peak 9 N). A reactive operator passes A, B, C on flat surfaces. |
| gains | A follows f = K_eq x depth (10 N at K_P = 500 up to 57 N at 6000); C holds ~10 N for every K_P. Damping ratio 0.3 makes contact unstable (bouncing up to 45 N even with saturation); 0.5-1.5 is safe. |
| press speed | C's transient peak falls from 25 N (R2 fully pressed in 0.05 s) to 11 N (1 s); it passes from ~0.15 s. Saturation cannot bound the transient before f_th is reached (as the paper notes). |
| estimate | controller on the estimate vs on the true force: peaks and means within 0.2 N (X peaks ~2 N higher from the 17 ms observer lag). Model mass error: 0.3 N (+-1 %), 0.5 N (+-3 %), 1-1.5 N (+-10 %) RMS error, all trials pass. Torque noise 0.3 Nm: ~0.8 N RMS error, which falsely triggers "contact" at the 0.5 N threshold; with a 1.5 N threshold every trial passes. K_O: 20/s lags (6 N errors at contact), 200/s amplifies noise; 60/s is the compromise. |
| curved | cylinder: C 35 N (fail); X with estimated normal 5.0 +- 0.6 N; fixed normal drifts 8.5 -> 2.5 N; true normal 5.0 +- 0.3 N. Dome: C 14 N; X 4.7 N; normal error 2 deg (estimated) vs 17 deg (fixed). |
| guide | operator whose stick drifts sideways (as in our human dome trials). Drift 2x the tangential speed: X path error 21 mm RMS on the dome (0/3 pass), 19 mm on the wall (2/3); Xguide 3 mm on both (3/3), force unchanged (~5 N). |

### Design notes and deviations from the paper

* **Rest estimate for saturation (Eq. 11):** the paper uses the last commanded position. Our joint servo lags the
  command by about 1 mm during fast motion, which settled the force at 12.7 N instead of 10 N; we use the measured
  probe position (forward kinematics) plus `f_n/Ke`. The steady force is then 9.8 N.
* **Transient overshoot:** saturation acts only once `f_n >= f_th`, so the peak depends on how fast R2 is pressed
  (C: 24 N if fully pressed in 0.1 s, 12 N in 0.3 s, 11 N in 1 s). The paper notes the same limitation.
* **Cue ranges:** full rumble at 20 N and full R2 resistance at 30 N (= K_h x full push), so pressing harder always
  feels different.
* Gains are scaled for the 240 Hz simulation (`config.py`), not the paper's values.
* **Inverse kinematics:** damped least squares with a null-space posture task (the Panda has 7 joints for a 6-D
  task): `dq = J^T (J J^T + lam^2 I)^-1 e + (I - J^+ J) k (q_rest - q)`, `q_rest` solved per surface. PyBullet's
  built-in IK drifted into joint limits on the long wall path.
* **Wall tool tilt:** a horizontal probe puts the Panda wrist (joint 6) at its limit at the board; tilted 60 deg
  down (like chalk) every joint keeps > 0.5 rad of margin. A sphere touches the board the same way at any tilt.

## Status

| Milestone | Content | State |
|---|---|---|
| 1 | DualSense over HID: sticks, R2, buttons in; rumble and R2 resistance out | done; tested on the real pad |
| 2 | PyBullet scene (plate, cylinder) and joint-torque force observer | done |
| 3 | Controller: Eqs. (3), (5)-(7), (10)-(12), (16), normal estimation, force tracking | done; unit tests |
| 4 | Trials: 8 scenarios; scripted / reactive / keyboard / DualSense operators; reset; logs; dashboards | done |
| 5 | Surfaces (slope, dome, wall letters) and simulation studies: gains, press speed, estimate robustness, curved, path guidance | done |
| 6 | User trials with the team (DualSense), Phase 4+5 report and slides | next |

## Layout

```
src/bteleop/config.py                      all parameters, with equation numbers
src/bteleop/devices/dualsense.py           DualSense in/out (pydualsense)
src/bteleop/devices/operators.py           scripted, reactive and keyboard operators
src/bteleop/sim/scene.py                   PyBullet Franka, probe, DLS IK with null-space posture, ground truth
src/bteleop/sim/surfaces.py                plate, slope, cylinder, dome, wall (ACG letters): geometry and paths
src/bteleop/estimation/force_observer.py   momentum observer: motor torques -> f_e
src/bteleop/control/controller.py          control law
src/bteleop/experiment/                    scenarios, trial loop, metrics, plots
src/bteleop/run.py                         command line (trials)
src/bteleop/studies.py                     simulation studies (gains, press speed, estimate, surfaces, curved, guide)
tools/test_dualsense.py                    hardware check
tests/                                     observer vs true force; control-law checks on an ideal wall
```
