"""Free practice: pick a surface and switch the supports on or off. This is NOT study data.

    python practice.py --surface wall --path-assist                 # the robot helps you stay on the line
    python practice.py --operator gamepad --surface plate           # your pressure, felt through the vibration

Supports: --path-assist (stay on the line), --force-limit (stops going deeper at 10 N, on by default), --force-hold
(the robot holds 5 N: the trigger then does nothing and there is no vibration), --haptics (on by default).
B / Circle ends the run, Start / Options restarts it. The trace is saved under results_test/practice/.
"""
import argparse
import csv
import time

from study_common import RESULTS_TEST, make_device  # also puts bteleop on the path

from bteleop.config import Config
from bteleop.control.controller import Mode
from bteleop.experiment.metrics import metrics
from bteleop.experiment.scenarios import METHODS
from bteleop.experiment.trial import run_trial
from bteleop.sim.surfaces import SURFACES


def practice_mode(path_assist, force_limit, force_hold, haptics):
    """(controller mode, haptics rendered) for the chosen supports; the same switches the study methods use."""
    return Mode(feedback="virtual" if haptics else "none", saturation=force_limit, force_track=force_hold,
                normal="est" if force_hold else "fixed", guide=path_assist), haptics


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--surface", default="plate", choices=list(SURFACES))
    ap.add_argument("--operator", default="dualsense", choices=["dualsense", "gamepad", "keyboard", "scripted"])
    ap.add_argument("--path-assist", action="store_true")
    ap.add_argument("--force-limit", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--force-hold", action="store_true")
    ap.add_argument("--haptics", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--vib-pattern", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--timeout", type=float, default=120.0, help="run time limit [s]")
    ap.add_argument("--headless", action="store_true", help="no window (testing with --operator scripted)")
    args = ap.parse_args()

    name = "path assist ON" if args.path_assist else "path assist off"       # shown in the 3-D view's readout
    METHODS[name] = practice_mode(args.path_assist, args.force_limit, args.force_hold, args.haptics)
    cfg = Config()
    cfg.sim.surface, cfg.task.timeout_s = args.surface, args.timeout
    device = make_device(args, cfg, 0)
    device.haptics_on = args.haptics
    try:
        rows = None
        while rows is None:                                                  # None = restart was pressed
            rows, info = run_trial(cfg, name, device, gui=not args.headless, hud=True)
    finally:
        device.close()
    if not rows:
        print("[practice] nothing was logged")
        return
    out = RESULTS_TEST / "practice"
    out.mkdir(parents=True, exist_ok=True)
    with open(out / f"{time.strftime('%Y%m%d_%H%M%S')}_{args.surface}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    m = metrics(rows, cfg, info)
    print(f"[practice] {args.surface}, {name}: peak force {m['fn_peak']} N, off the line by {m['path_err_rms_mm']} mm "
          f"(max {m['path_err_max_mm']} mm), line covered {m['coverage_pct']} %, time {m['time_s']} s")


if __name__ == "__main__":
    main()
