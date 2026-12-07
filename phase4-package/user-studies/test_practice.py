"""Free practice and briefing checks:   python test_practice.py   (needs pybullet; no pad, no window)"""
import numpy as np

import study_common as sc  # first: puts bteleop on the path
from practice import practice_mode
from study1_panel_inspection import STUDY as S1
from study2_curved_part import STUDY as S2

from bteleop.config import Config
from bteleop.devices.operators import Scripted
from bteleop.experiment.metrics import metrics
from bteleop.experiment.scenarios import METHODS
from bteleop.experiment.trial import run_trial


def drifting_run(path_assist):
    """A person whose stick drifts sideways, keeping their own pressure (limit and feedback on)."""
    METHODS["t"] = practice_mode(path_assist, force_limit=True, force_hold=False, haptics=True)
    cfg = Config()
    cfg.sim.surface, cfg.task.timeout_s = "plate", 20.0
    rows, info = run_trial(cfg, "t", Scripted(cfg, push=0.5, wander=2.0, seed=1), verbose=False)
    cue = np.median([r["a_vib"] for r in rows if r["contact_true"]])
    return metrics(rows, cfg, info)["path_err_rms_mm"], float(cue)


def test_path_assist_helps_and_pressure_is_still_felt():
    (free, cue_free), (helped, cue_helped) = drifting_run(False), drifting_run(True)
    print(f"  off the line: {free} mm without help, {helped} mm with help; cue {cue_free:.2f} / {cue_helped:.2f}")
    assert helped < free / 3, (free, helped)
    assert cue_free > 0.3 and cue_helped > 0.3, (cue_free, cue_helped)       # unlike force hold, which is silent


def test_briefing_warns_only_where_the_robot_holds_the_force():
    assert "trigger does nothing" in sc.briefing_payload(S2)["how"]
    assert "trigger does nothing" not in sc.briefing_payload(S1)["how"]


if __name__ == "__main__":
    test_briefing_warns_only_where_the_robot_holds_the_force()
    test_path_assist_helps_and_pressure_is_still_felt()
    print("ok")
