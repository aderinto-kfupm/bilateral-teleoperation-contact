"""Study 3: polishing a ring on a dome (pressure-vessel end cap, radome, helmet shell).

The path is a circle around the top of a sphere, so the surface normal turns all the way round and it is easy to
drift sideways.   Compares the paper's method (C), the force-tracking extension (X), and X with the path-guidance
virtual fixture (Xguide, shared control).   Tests H4 and the benefit of guidance.   About 9 minutes per participant.

    python study3_dome_polishing.py --participant P01
"""
from study_common import Study, run_study

STUDY = Study(
    key="s3",
    title="Study 3: dome polishing (circular path)",
    surface="dome",
    conditions=["C", "X", "Xguide"],
    story=("SCENARIO: you are polishing a circular band around the top of a domed pressure-vessel end cap with a "
           "robot arm. The band has to be covered all the way round with steady, light contact; pressing more than "
           "20 N leaves marks."),
    task=("Lower the probe onto the dome at the start of the yellow ring, then go once round the ring (left stick) and "
          "finish where you started. In some conditions the robot helps with the pressing and keeps you near the "
          "ring: just keep moving along it."),
    tests="H4: X vs C. Guidance: Xguide vs X (path error RMS/max, coverage, completion time, workload).",
)

if __name__ == "__main__":
    run_study(STUDY)
