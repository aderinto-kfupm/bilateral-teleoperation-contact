# Simulation: safe bilateral teleoperation of surface contact (PyBullet)

Implements the report's architecture (Fig. 1) on a Franka Panda in PyBullet and measures the report's hypotheses H1-H4 (Sec. VII).

```
src/python/teleop/
  controller.py       the paper's control law (pure numpy): blocks 1-4, 8, 9 of Fig. 1
  scene.py            PyBullet: Franka + probe + rigid plane/curved surface, contact wrench, IK (blocks 5-7)
  run.py              scenarios, operators, per-step logging, metrics, plots, GUI overlay
  pilot.py            Phase 3 pilot sweep (push depth x scenario)
  render.py           offscreen render of the scene for the reports
  tune.py             gain sweep (admittance + virtual feedback) -> results/<stamp>/tune.{csv,json}, figures/tune.pdf
  tests/test_controller.py  4 self-checks of the control law against an ideal spring wall (no PyBullet)
  tests/test_scene.py       geometry check of the sinusoidal heightfield (needs PyBullet)
```

## Quick start

```powershell
.\scripts\sim.cmd                             # self-check, then GUI run of scenario C
.\scripts\sim.cmd --scenario all --operator scripted  # any run.py arguments pass straight through
```
`scripts/sim.cmd` finds the `franka-haptics` env itself (override with `SIM_PY`), checks the packages, and runs the self-check first.
Git Bash / Linux / macOS: `./scripts/sim.sh` (or `make sim`) does the same with the same arguments (falls back to `python3` on PATH if the conda env is absent).

Full from-scratch walkthrough: [setup.md](setup.md).

## Run (manual)

Use the `franka-haptics` conda env from `src/haptic-control/QUICKSTART.md` (plus `matplotlib==3.9.2`; keep `numpy==1.26.0`, newer numpy breaks opencv/pybullet there).

```powershell
$PY = "$env:USERPROFILE\miniconda3\envs\franka-haptics\python.exe"
$env:PYTHONPATH = "src\python"
& $PY tests\test_controller.py                                  # sanity check, 1 s
& $PY -m teleop.run --scenario all --operator scripted           # H2 test: operator keeps pushing into the surface
& $PY -m teleop.run --scenario all --operator reactive           # H1 test: operator eases off as the cue grows
& $PY -m teleop.run --scenario C --gui                           # watch one scenario in real time
& $PY -m teleop.run --scenario C --operator dualsense --gui      # drive it yourself with the PS5 controller
```
`--scenario` takes `baseline A B C X Xfixed Xoracle W Wfixed Woracle`, or `planar` / `curved` / `wavy` / `all`. Each run takes about 1 s of wall time headless.
`python -m teleop.tune` sweeps the admittance and virtual-feedback gains (about 10 min, headless; part of `make reproduce`).

## Scenarios (report Sec. VII-B)

| Name | Surface | Admittance | Feedback to operator | Saturation | Notes |
|---|---|---|---|---|---|
| `baseline` | plane | off (direct IK) | none (visual only) | no | direct Cartesian teleop |
| `A` | plane | on | **measured** force -> vibration | no | paper scenario A |
| `B` | plane | on | **virtualized** (motion error) | no | paper scenario B |
| `C` | plane | on | virtualized | **yes** | the paper's method |
| `X` | curved (R = 0.3 m) | on | virtualized | yes | extension: `f_des` = 5 N + online normal estimate |
| `Xfixed` | curved | on | virtualized | yes | extension ablation: normal fixed to +z |
| `Xoracle` | curved | on | virtualized | yes | upper bound: ground-truth normal |
| `W` | wavy (crest, trough, crest) | on | virtualized | yes | extension on a second geometry: `z = a cos(k(x - 0.45))`, a = 15 mm, period 0.2 m, so the path is convex, concave, convex; online normal estimate |
| `Wfixed` | wavy | on | virtualized | yes | ablation: normal fixed to +z |
| `Woracle` | wavy | on | virtualized | yes | upper bound: ground-truth contact normal |

## What you can observe

**GUI** (`--gui`): yellow path line; red force arrow at the probe (length and brightness scale with force); green marker = operator reference `p_h`, blue marker = robot command `p_c`; text line with scenario, phase, normal force, `a_vib`, `a_trig`, saturation state.

**Per run, in `results/<stamp>/`:**

| File | Content |
|---|---|
| `<scen>.csv` | every 1/240 s step: operator command `u`; `p_h`, `p_d`, `p_c`; measured tip pose; raw contact force; filtered normal force `fn`; virtual feedback `f_hn`; cues `a_vib`, `a_trig`; saturation flag; contact flag and #points; normal error (used and estimated vs ground truth); tip-to-surface distance; IK error; joint-limit flag; control-step time |
| `<scen>.png` | dashboard: forces vs thresholds, cues + saturation shading, z references vs tip, penetration/contact loss, normal error |
| `summary.csv/.json` | Sec. VII-C metrics: success + failure reason, completion time, peak/mean/std force, RMS force error vs `f_des`, time above `f_th`/`f_stop`, contact-loss count/duration, path error, coverage, cue variation (H1), command oscillation (H1), saturation activity, normal-estimate error, loop timing |
| `comparison.png` | all scenarios overlaid (force and vibration cue) |

Failure = peak normal force > 20 N, contact loss > 1 s, joint-limit hit, or timeout (constants at the top of `teleop/run.py`).

## Results of the shipped configuration (seed 0)

| H | Evidence | Result |
|---|---|---|
| **H2** saturation limits force | scripted operator, peak force: baseline **154 N**, A/B **35.5 N**, C **10.6 N**. Time above `f_stop`: 6.5 / 5.8 / 5.8 / **0 s** | supported |
| **Paper claim**: feedback shows intent, force stays bounded | in C the virtual feedback climbs to about 42 N while the real force stays at about 10 N (`C.png`, top panel) | reproduced |
| **H1** virtualized feedback is smoother | cue variation `cue_hf_rms`: A 1.27 -> B 0.61 (scripted); 1.23 -> 0.52 (reactive) | supported (cue signal). Operator-command oscillation is equal (0.01) because the operator model is simple |
| **H4** normal estimation helps on curved surfaces | RMS force error vs 5 N: `X` **0.28 N**, `Xfixed` 1.30 N, `Xoracle` 0.39 N. Mean normal error 1.8 deg vs 9.4 deg (fixed) | supported |
| **H4** on a second geometry (wavy, convex + concave) | RMS force error vs 5 N: `W` **1.01 N**, `Wfixed` 2.74 N, `Woracle` 0.71 N. Mean normal error 2.9 deg vs 16.4 deg (fixed). Same ordering as the cylinder; absolute errors are about 3x larger because the heightfield facets add force noise (1 N std against 0.23 N) | supported |
| **Gain tuning** (`teleop.tune`, 81-point grid over `KP`, `Md`, `zeta`, `Dh`; `Kh = KP`) | All 81 runs succeed; 39 keep the scripted-operator peak force <= 11 N (1.1 `f_th`). Selected `KP` 1500, `Md` 2, `zeta` 1.5 (`KD` 164), `Dh` 10 against the shipped `zeta` 1.0, `Dh` 25: cue variation 0.52 -> 0.38, curved-surface force error 0.28 -> 0.23 N, peak 10.64 -> 10.96 N. Identical over seeds 0-9 (std <= 0.004). `Params` defaults are **not** changed | selected gains are an option, not adopted |
| **H3** haptics vs visual-only | not testable with a model operator; needs the DualSense with a human (`--operator dualsense`, baseline vs A-C) | open |
| Real-time margin | max control step 0.9 ms against a 4.17 ms period | ok |

## Decisions and deviations you should know about

- **Soft contact is deliberate.** Surface and probe get `contactStiffness`, giving a clean linear spring: effective `Ke` = 5000 N/m (half the per-body 1e4, Bullet combines the two in series). This is what makes the paper's `K_eq` formula (Eq. 9) usable. `Params.Ke` must match; if you change `Scene(Ke=...)`, set `Params.Ke = Ke/2`.
- **Heightfield contact stiffness is calibrated, not nominal.** The sinusoidal surface is a PyBullet heightfield, and the probe touches 3-4 triangles at once; each adds its own spring, so with the plane's stiffness the net was 12.9 N/mm (spread 8-17.5) instead of 5. `WAVE_KS` in `scene.py` lowers the per-body stiffness until the measured force per penetration matches 5 N/mm (median 4.9-5.0, 10th-90th percentile 4.4-5.7). The plane and cylinder are single-point contacts and need no correction. After changing the heightfield sampling or `Ke`, re-measure force / penetration from a `W` run.
- **Cue variation is not comparable across surfaces.** The facets leave about 1 N of force noise on the wavy surface (0.23 N on the cylinder), so `cue_hf_rms` there (1.1-2.0) cannot be set against the cylinder's (about 0.5). Compare scenarios on the same surface only.
- **H1 command oscillation cannot be separated with the model operators.** The vertical command `u_z` is non-zero for only about a fifth of the trace, and the reactive operator barely changes it between A and B, so `cmd_osc_rms` reads about 0.01 for both. The metric is well defined; the operator model gives it nothing to measure. It needs a human at the controller (same dependency as H3).
- **How to read the tuning result.** Cue variation falls monotonically with more damping (`zeta`), more mass (`Md`) and lower `Dh`, so it has no interior optimum; the limit on peak force (11 N, the slack `tests/test_controller.py` already uses) is what stops the sweep, and the selected point moves if that limit moves. `Dh` only reshapes the cue (peak force and curved-surface error are identical across `Dh`). `KP` = 750 never meets the force limit. Peak force varies by only about 1 N over the whole grid, because saturation, not the gains, bounds it. The seed only perturbs the tangential tremor, so the 10-seed agreement shows the result is deterministic, not that it is robust to other operator behaviour, surfaces or stiffness.
- **Tuning on the H1 metric.** The sweep minimises `cue_hf_rms`, which is also H1's evidence. If tuned gains are adopted, scenario A (feedback from measured force, no `Kh`/`Dh`) is unaffected while B and C get smoother, which flatters H1. Report H1 with the shipped gains, or tune on a different objective.
- **Rest position estimate.** The paper takes `p_e` as the last compliant command when saturation starts. That command already sits `fn/Ke` inside the spring, so the force settled at 12.4 N instead of 10 N. `Params.rest_correction=True` (default) adds `fn/Ke`; set it to `False` for the paper-literal behaviour.
- **Saturation release.** The paper does not say when saturation ends. Here it releases once the force is under half of `f_th` and the operator reference is no deeper than the saturation value.
- **Extension force tracking** uses the admittance plus an outer integral loop on the normal force error (`k_force`). The admittance alone only reaches `f_des/KP` past its reference and lost contact on the falling dome (found in testing).
- **Phantom cue removed.** With `f_des` > 0 the admittance holds a `f_des/KP` offset in free space, which made the virtual cue buzz before contact; it is subtracted. In the extension the cue is therefore a deviation-from-desired-force cue.
- **Frames.** Everything is in the world-aligned base frame with fixed tool orientation, so the rotation matrices in Eqs. (4)-(7) are identity. Saturation acts along the surface normal, which equals the paper's per-axis rule on the plane.
- **DualSense.** Sticks drive the probe; vibration motors play `a_vib` (low) and a scaled `a_trig` (high). Adaptive-trigger resistance needs `pydualsense`/HID and is **not** driven; it is logged and shown in the overlay only.
- **Operators are models, not people.** `scripted` pushes into the surface on purpose (tests the safety mechanism); `reactive` adds a 150 ms delay and a lag and eases off as the cue grows. Neither replaces the user study.
- Not modelled: communication delay (the report excludes it; control step time is logged), orientation control, force-sensor noise beyond a 1st-order filter.
