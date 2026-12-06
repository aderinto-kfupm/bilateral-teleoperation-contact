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
- `--vib-pattern` turns the rumble into a pattern (steady, pulses, two-motor warning) instead of amplitude only; feel it first
  with `python ..\src\bteleop\tools\test_dualsense.py --step 5`, and use the same setting for every participant of a study (it is
  recorded in `session.json`).
- Options on the pad restarts a trial, Circle ends it. `--trials N` changes the number of scored trials, `--no-practice`
  skips the practice trial, `--operator keyboard` runs without a pad.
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
