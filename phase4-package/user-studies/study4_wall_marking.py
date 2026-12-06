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
    objective=("Write the letters A, C and G on the board in one stroke: follow the yellow line from the green START flag to the "
               "red FINISH flag (82 cm), with the chalk touching the board the whole way."),
    fail_force="You press harder than 20 N: the chalk breaks.",
    fail_contact="The chalk lifts off the board for more than 1 second: the stroke is broken.",
    fail_path="You skip more than 10 % of the letters: only the parts you touch within 2 cm of the yellow line count as written.",
    fail_end="You stop early, or do not reach the FINISH flag within {limit} seconds.",
)

if __name__ == "__main__":
    run_study(STUDY)
