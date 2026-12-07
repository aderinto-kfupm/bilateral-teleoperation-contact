"""Study 1: inspecting a flat panel (aircraft skin, car door, solar panel).

Replicates the paper's comparison on the simplest geometry: no assistance (baseline), raw force cue (A),
virtualized cue (B), virtualized cue + force saturation (C).   Tests H1 (B smoother than A), H2 (C lowers
the peak force), H3 (cues beat vision alone).   About 13 minutes per participant.

    python study1_panel_inspection.py --participant P01
"""
from study_common import Study, run_study

STUDY = Study(
    key="s1",
    title="Study 1: flat panel inspection",
    surface="plate",
    conditions=["baseline", "A", "B", "C"],
    story=("SCENARIO: you are inspecting a freshly painted aircraft panel with a contact probe on a robot arm, "
           "controlled from a distance. The probe must stay touching the panel so the reading is valid, but the "
           "paint is damaged if you press too hard (more than 20 N)."),
    task=("Lower the probe onto the panel (right stick), pull R2 gently to keep contact, and slide along the yellow "
          "line to its far end (left stick) without losing contact for more than 1 s and without pressing hard."),
    tests="H1: B vs A (cue smoothness, command oscillation). H2: C vs B (peak force, time above 10 N). H3: A/B/C vs baseline.",
    objective=("Inspect the marked line: slide the probe from the green START flag to the red FINISH flag (20 cm), "
               "touching the panel the whole way."),
    fail_force="You press harder than 20 N: the paint is damaged.",
    fail_contact="The probe lifts off the panel for more than 1 second: the inspection reading is lost.",
    fail_path="You skip more than 10 % of the line: only the parts you touch within 2 cm of the line count as inspected.",
    fail_end="You stop early, or do not reach the FINISH flag within {limit} seconds.",
)

if __name__ == "__main__":
    run_study(STUDY)
