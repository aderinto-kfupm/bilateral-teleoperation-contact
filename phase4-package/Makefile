.PHONY: all assets paper slides report studies-check ui test sync-src clean

# PY must be a Python with pybullet, numpy and matplotlib (the `bteleop` environment); LaTeX needs latexmk.
PY ?= python

all: assets paper slides report

# The on-screen launcher for running the user studies (same as double-clicking user-studies/launch_studies.bat).
ui:
	$(PY) user-studies/study_ui.py

# The implementation's own tests (src/bteleop/tests); no pad and no window needed.
test:
	cd src/bteleop && $(PY) -m pytest -q

# Refresh src/bteleop from the repository's bteleop/ (the place to develop), then commit the result.
sync-src:
	$(PY) tools/sync_src.py

# Tables and figures used by the paper, the report and the slides: generated, never typed by hand.
assets:
	$(PY) tools/make_tables.py
	$(PY) tools/render_surfaces.py
	$(PY) tools/pilot_sweep.py

paper:
	cd paper && latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex

slides:
	cd slides && latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex

report:
	cd report && latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex

# Runs all four study scripts end to end with a scripted operator (no person, no window) into a scratch folder
# and analyses it. The data are synthetic: they test the pipeline, they are not results.
studies-check:
	for s in study1_panel_inspection study2_curved_part study3_dome_polishing study4_wall_marking; do \
	  $(PY) user-studies/$$s.py --participant P01 --dry-run --trials 1 --no-practice --out user-studies/_dryrun || exit 1; done
	$(PY) user-studies/analyze.py --results user-studies/_dryrun --out user-studies/_dryrun/analysis

clean:
	cd paper && latexmk -C
	cd slides && latexmk -C
	cd report && latexmk -C
