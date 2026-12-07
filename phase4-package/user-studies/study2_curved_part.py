"""Study 2: following a seam over a curved part (pipe, storage tank, wing leading edge).

The surface curves away along the path, so a fixed "stop here" depth (method C) lets the force swing, while the
force-tracking extension (X) regulates it.   Tests H3 (cues beat vision alone) and H4 (the extension copes with
curvature).   About 9 minutes per participant.

    python study2_curved_part.py --participant P01
"""
from study_common import Study, run_study

STUDY = Study(
    key="s2",
    title="Study 2: curved part (pipe or tank wall)",
    surface="cylinder",
    conditions=["baseline", "C", "X"],
    story=("SCENARIO: you are checking a weld seam along the top of a large pipe with a contact probe on a robot arm. "
           "The pipe curves away from you along the seam, so the right pressing depth changes as you move. "
           "Pressing more than 20 N can dent the pipe."),
    task=("Lower the probe onto the pipe, then follow the yellow seam to its end, staying in contact the whole way. "
          "In some conditions the robot adjusts the pressing itself: if so, just keep steering along the line."),
    tests="H3: C and X vs baseline. H4: X vs C on curvature (RMS error to the 5 N target, peak force, contact loss).",
    objective=("Scan the weld seam over the top of the pipe: slide the probe along the seam from the green START flag to the red "
               "FINISH flag (20 cm), touching the pipe the whole way."),
    fail_force="You press harder than 20 N: the pipe wall is dented.",
    fail_contact="The probe lifts off the pipe for more than 1 second: the weld scan is interrupted.",
    fail_path="You skip more than 10 % of the seam: only the parts you touch within 2 cm of the seam count as scanned.",
    fail_end="You stop early, or do not reach the FINISH flag within {limit} seconds.",
)

if __name__ == "__main__":
    run_study(STUDY)
