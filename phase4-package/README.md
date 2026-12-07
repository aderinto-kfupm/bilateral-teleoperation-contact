# Phase 4-5 package

Everything for the Phase 4-5 hand-in in one folder, including the implementation.

| Folder | What | Build / run |
|---|---|---|
| `src/` | the full project implementation: `src/bteleop/` is the v2 code (control law, joint-torque force observer, DualSense input and haptic output, five surfaces, trial runner, simulation studies, 20 tests). A snapshot of the repository's `bteleop/` (see `src/SNAPSHOT.md`) | `pip install -e src/bteleop`, then `cd src/bteleop && python -m pytest -q` |
| `paper/` | the write-up (IEEEtran), improved from the Phase 3 report `writeup/draft.tex`; own `references.bib` (all entries checked against Crossref) | `cd paper && latexmk -pdf main.tex` |
| `slides/` | presentation, Beamer, light theme in the KFUPM logo's green | `cd slides && latexmk -pdf main.tex` |
| `report/` | progress report: traceability of the instructor's seven points to code and evidence, plus the whole project (system, results, evaluation plan, limitations) | `cd report && latexmk -pdf main.tex` |
| `user-studies/` | four user-study scripts (PS5 DualSense), shared runner, analysis, and an on-screen launcher (study, participant ID, consent and ratings as forms); see its README | double-click `user-studies/launch_studies.bat` (or `python study1_panel_inspection.py --participant P01`) |
| `web-studies/` | the same four studies in the browser (<https://studies.abdurrahmanaderinto.com>): the unchanged Python runs in the participant's browser, the server stores results; see its README | `python web-studies/test_server.py`; deployed from `/docker-compose.coolify.yml` |
| `shared/` | figures, tables and the block diagram used by all three documents (generated; the transparent KFUPM logo is `shared/figures/kfupm_logo.png`) | `make assets` |
| `tools/` | `make_tables.py` (from `src/bteleop/docs/studies/summary.md`), `render_surfaces.py`, `pilot_sweep.py`, `remove_logo_bg.py`, and `sync_src.py` (refreshes `src/`) | |

`make all` builds the assets and the three PDFs; `make studies-check` tests the study pipeline with a scripted operator.
Python commands need an environment with pybullet, numpy and matplotlib (pydualsense and opencv-python for the pad and the
close-up window); install steps are in `src/bteleop/README.md`. The scripts in `tools/` and `user-studies/` import the
implementation from `src/bteleop/src` directly, so `pip install -e` is optional for them.

## Where the numbers come from

The tables and figures in the three documents are generated, not typed. They come from `python -m bteleop.studies all`
(its output is committed in `src/bteleop/docs/studies/`) through `tools/make_tables.py`, plus `tools/pilot_sweep.py` and
`tools/render_surfaces.py`. The sentences in the text quote those tables. Regenerate after any change to the code.

## Status

All seven instructor points are implemented and verified in simulation (report, Sec. II). The user studies are scripted and
tested end to end with a scripted operator; **no human data has been collected**, so the paper and slides report the
simulation results and the study design only. The vibration pattern (on by default, `--no-vib-pattern`) is unit-tested but has not
been felt on the real pad.

## Notes

- `src/bteleop/` is a copy. The repository's `bteleop/` stays the place to develop; after changing it, run
  `python tools/sync_src.py` (`make sync-src`) and commit the refreshed snapshot. `src/SNAPSHOT.md` records the revision.
- `CLAUDE.md` names `writeup/main.tex` as the paper's single entry point. This package holds its own `paper/main.tex` (and
  `report/main.tex`, `slides/main.tex`) as requested for the hand-in; if the paper should live in `writeup/`, copy
  `paper/main.tex` and `paper/references.bib` there and change the `\graphicspath` and `\input` paths.
- `shared/figures/kfupm_logo.png` was made from `image copy.png` with `tools/remove_logo_bg.py` (outer white removed).
