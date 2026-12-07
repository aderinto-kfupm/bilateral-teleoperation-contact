# User studies: experimenter guide

Four studies, one script each. A participant uses a PS5 DualSense to drive the simulated Franka arm and then rates
what they felt. Everything is logged under the participant ID only (no names).

| Script | Real-world story | Surface | Conditions (order set per participant) | About |
|---|---|---|---|---|
| `study1_panel_inspection.py` | inspect a painted aircraft panel | plate | baseline, A, B, C | 13 min |
| `study2_curved_part.py` | follow a weld seam over a pipe | cylinder | baseline, C, X | 9 min |
| `study3_dome_polishing.py` | polish a ring on a dome end cap | dome | C, X, Xguide | 9 min |
| `study4_wall_marking.py` | write ACG on a vertical board | wall | baseline, C, Xguide | 12 min |

Conditions: `baseline` = direct position teleoperation, no cue; `A` = admittance, cue from the measured force; `B` = cue
from the virtual force; `C` = B + force saturation (the paper's method); `X` = C + force tracking along an estimated
normal; `Xguide` = X + path guidance. Hypotheses H1-H5 are in the report (Sec. V).

## Launcher (recommended)

Double-click `launch_studies.bat` (or run `python study_ui.py`). Pick the study, type the participant ID ("Next free ID"
suggests one and the page shows the condition order for it), choose the controller and press **Start session**. Consent, the
background questions, the 1-7 ratings and every "press Start" prompt appear as on-screen forms; the PyBullet window and the
close-up window open as usual. Data are written exactly as with the terminal scripts below, which are what the launcher runs.

- **Free practice** (bottom of the setup page, or `python practice.py`): pick a surface and switch path help, the 10 N depth
  limit, force hold and feedback on or off, to feel what each support does. It is not study data (`results_test/practice/`).
- **Buttons:** *Check the pad* opens the hardware test in a console; *Test run (no person)* runs the flow with a scripted
  operator and saves nothing under `results/`; *Open results folder*; *Analyze results* (runs `analyze.py`).
- **What the participant sees.** After consent, a **briefing** (a picture of the scene, the situation, the objective, how to do
  it, the four ways to **fail**, the controls) that must be confirmed before anything starts; a reminder of the objective and
  the failure rules before every trial; and after every trial a **result card** that ticks or crosses each rule (pressure under
  20 N, contact never lost for more than 1 s, at least 90 % of the line covered, FINISH reached in time). The rules are exactly
  the ones the scoring applies, worded for the scenario (paint damaged, weld scan interrupted, band left uneven, chalk breaks).
  The card shows no numbers and no method names. *Preview briefing* on the setup page shows any briefing as the participant sees it.
- **The log is hidden on purpose**: it names the method. Keep it hidden while the participant can see the screen.
- The launcher minimises while a trial runs and comes back for the next prompt. Press Circle on the pad (or close the PyBullet
  window) to end a trial early. *Stop session* stops at the next prompt; during a trial it asks first, then stops at once and
  switches the pad's rumble and trigger off.
- If a session stops, start the same participant again: conditions already rated are skipped.
- **Testing without a DualSense:** choose *Gamepad test* to use an Xbox-style pad (an 8BitDo in X-input mode, ...) through
  Windows' XInput, nothing to install. Same sticks and RT trigger, Start = restart, B = finish, Y = camera view; the rumble follows
  the cue, but there is **no trigger resistance**. Such sessions (and keyboard ones) are saved in `results_test/`, never in
  `results/`, so they cannot reach the analysis. The live studies use the DualSense.
- Needs pybullet, numpy, matplotlib, pydualsense and opencv-python. The `.bat` looks for the `bteleop` conda environment; set
  `BTELEOP_PY=C:\path\to\python.exe` to use another Python.
- `python study_ui.py --selftest` (or `launch_studies.bat --selftest`) checks the launcher end to end with a scripted operator in
  about 25 s, no pad needed.

## Before the first participant

1. Environment with pybullet, numpy, matplotlib, pydualsense and opencv-python (see `../src/bteleop/README.md`, "Install").
2. Connect the pad by USB-C, close Steam / DS4Windows / DSX, then run `python ../src/bteleop/tools/test_dualsense.py`
   (sticks, rumble, R2 resistance, spring). Do this on every machine used for the studies.
3. Do a dry run with no person: `python study1_panel_inspection.py --participant P99 --dry-run`
   (scripted operator, no window, random questionnaire answers; the data are synthetic, delete them after).

## Running a session

```bat
cd phase4-package\user-studies
python study1_panel_inspection.py --participant P01
```

- The number in the ID sets the condition order (Williams design), so give participants consecutive IDs per study
  (P01, P02, ...). Order and mapping to methods are printed for you and saved in `session.json`; the participant sees only
  "Condition 1, 2, ...".
- Keep the terminal on the experimenter's screen: it names the method. The participant sees the PyBullet window and the
  close-up window.
- Flow: consent and background (first study only) -> task story and controls are shown -> per condition: 1 practice trial,
  2 scored trials (press Enter to start each), a 1-7 questionnaire -> final questions.
- The rumble is a pattern by default (soft hum, thumps, solid buzz); `--no-vib-pattern` makes it amplitude only. Feel
  it first with `python ..\src\bteleop\tools\test_dualsense.py --step 5` (`check_gamepad.py --step 3` for an XInput pad), and use
  the same setting for every participant of a study (it is recorded in `session.json`).
- In the force-tracking conditions (`X`, `Xguide`) the robot holds 5 N: the trigger has no effect and there is no vibration
  or resistance. That is the design, not a pad fault. `baseline` has no cues either.
- Options on the pad restarts a trial, Circle ends it. `--trials N` changes the number of scored trials, `--no-practice`
  skips the practice trial, `--operator gamepad` or `keyboard` runs without a DualSense (saved in `results_test/`).
- If a session stops, run the same command again: conditions that already have a questionnaire row are skipped.
- Consent: the script asks whether the participant read the information sheet and agreed. Prepare that sheet yourself
  (purpose, 30-45 min, voluntary, can stop any time, data stored under an ID only).

## Output (not committed)

`results/<participant>/<study>/`: `participant.json`, `session.json` (order, git revision, final answers),
`trials.csv` (one row of metrics per scored trial), `questionnaire.csv` (1-7 ratings), and for every trial a 240 Hz
`.csv` trace plus a `.png` dashboard.

## Analysis

```bat
python analyze.py
```

Writes `analysis/<study>_conditions.csv/.tex`, `<study>_tests.csv` (Wilcoxon signed-rank on participant means, with the
number of pairs) and `<study>.png` (peak force, path error, workload per condition). The participant is the unit; with a
handful of participants only large effects can show, so report `n` with every result.

## Questionnaire items (1-7)

mental demand, effort, frustration, success (the raw NASA-TLX items, Hart and Staveland 1988); "I could tell how hard the
probe was pressing"; "I was confident I was not pressing too hard"; "how far I pulled R2 felt like it controlled how much
force was applied"; and, for conditions with cues, "the vibration felt different when I pressed harder" and "the vibration
and trigger resistance helped me".
