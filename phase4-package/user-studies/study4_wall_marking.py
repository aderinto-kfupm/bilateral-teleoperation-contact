"""Study 4: marking letters on a vertical board (the paper's blackboard task; cleaning or labelling a wall, window
or fuselage side).

A long path with sharp corners on a vertical surface, with the tool tilted 60 degrees like a piece of chalk.
Compares no assistance (baseline), the paper's method (C) and shared control (Xguide).   Tests H3 and guidance on a
complex path.   About 12 minutes per participant (the path is 82 cm, trial limit 61 s).

    python study4_wall_marking.py --participant P01
"""
from study_common import Study, run_study

STUDY = Study(
    key="s4",
    title="Study 4: vertical board, writing ACG",
    surface="wall",
    conditions=["baseline", "C", "Xguide"],
    story=("SCENARIO: a robot arm has to mark the letters A, C, G on a vertical board, as in the original paper's "
           "blackboard experiment (think of labelling a panel or cleaning a window). The tool touches the board like "
           "a piece of chalk: it must stay in contact to leave a mark, and pressing more than 20 N breaks the tool."),
    task=("Bring the probe to the board at the start of the yellow line, then trace A, C, G in one stroke, left to "
          "right as you see them (left stick: right and up). Keep contact the whole way. In some conditions the robot "
          "helps with the pressing and with staying on the line."),
    tests="H3: C vs baseline. Guidance: Xguide vs C (path error, coverage, time, workload) on a long, cornered path.",
)

if __name__ == "__main__":
    run_study(STUDY)
