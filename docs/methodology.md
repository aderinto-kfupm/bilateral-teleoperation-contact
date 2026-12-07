# Methodology and reproducibility

Living companion to `writeup/main.tex`. Keep it in sync with the code.

## Problem statement
One paragraph. State what is given, what is sought, and the performance criterion.

## Assumptions
| ID | Assumption | Where used |
|---|---|---|
| A1 | | |

## Notation
| Symbol | Meaning | Units | Code name |
|---|---|---|---|
| | | | |

## Equation-to-code map
| Eq. in paper | File and function |
|---|---|
| | |

## Experiments
| ID | Purpose | Entry | Seed | Output |
|---|---|---|---|---|
| E1 | Planar: baseline, A, B, C (H1, H2) | `python -m teleop.run --scenario planar --operator scripted` (and `reactive`) | 0 | `results/<stamp>/summary.csv`, `<scen>.png` |
| E2 | Curved (cylinder) and wavy (heightfield): `X*`, `W*` (H4) | `python -m teleop.run --scenario curved` / `wavy` | 0 | `results/<stamp>/summary.csv`, `<scen>.png` |
| E3 | Gain sweep over `KP, Md, zeta (-> KD), Dh` with `Kh = KP`; default vs selected over 10 seeds | `python -m teleop.tune` | 0 (sweep), 0-9 (confirmation) | `results/<stamp>/tune.{csv,json}`, `figures/tune.pdf` |

`make reproduce` runs E1/E2 (scripted operator, all scenarios) and then E3. H3 needs a human at the controller and is not run here.

## Metrics
Computed by `metrics()` in `teleop/run.py`, over the trace window (phases `trace`/`manual`). Contact = filtered normal force `fn` > 0.5 N.

| Metric (summary column) | Definition | Hypothesis |
|---|---|---|
| success, fail_reason | run reached x = 0.65 m, peak `fn` <= `F_FAIL`, longest contact loss <= `LOSS_FAIL_S`, no joint-limit proximity (< 0.02 rad) | H2 |
| fn_peak, fn_mean, fn_std | max over the trace; mean and std over contact samples [N] | H2 |
| t_above_fth_s, t_above_fstop_s | time with `fn` > `f_th` (10 N) and > `f_stop` (12 N) [s] | H2 |
| fn_rms_err | RMS of `fn - f_des` over contact samples, only when `f_des` > 0 [N] | H3, H4 |
| contact_loss_count / _total_s / _max_s | runs of lost contact after first contact | H3 |
| path_err_rms_mm | sqrt(mean(y^2 + gap^2)), `gap` = signed probe-to-surface distance (`Scene.gap`) | H4 |
| coverage_pct | share of 20 equal x-bins on 0.45-0.65 m with at least one contact sample | H3 |
| cue_hf_rms | RMS of d(`a_vib`)/dt, feedback variation [1/s] | H1 |
| cmd_osc_rms | RMS of d(`u_z`)/dt, operator-command oscillation [m/s^2]; not separable with the model operators (see simulation.md) | H1 |
| saturation_activity_pct | share of trace samples with saturation latched | H2 |
| normal_err_mean_deg / _max_deg | angle between the normal the controller used and the ground-truth contact normal, over contact samples; 0 by construction for `normal="oracle"` | H4 |
| completion_time_s, ctrl_ms_*, ik_err_max_mm | trace duration; controller step time; worst IK position error | feasibility |

Thresholds in `run.py`: `F_FAIL` = 20 N, `LOSS_FAIL_S` = 1 s, `TIMEOUT_S` = 25 s. **TODO (author): the repo records no rationale for 20 N and 1 s (20 N is 2 x `f_th`); justify or cite before submission.** Compare `cue_hf_rms` only between scenarios on the same surface.

## Reproducibility checklist
- [ ] Clean clone + `make reproduce` regenerates every figure and table.
- [ ] Seeds fixed; solver, step size, and tolerances stated in paper and code.
- [ ] Software versions recorded in [environments.md](environments.md).
- [ ] Data provenance and license documented in `data/README.md`.
- [x] Hyperparameters in `teleop/controller.py` (`Params`), tuning ranges in `teleop/tune.py` (`GRID`).
- [ ] Baselines run with identical settings and budgets.
