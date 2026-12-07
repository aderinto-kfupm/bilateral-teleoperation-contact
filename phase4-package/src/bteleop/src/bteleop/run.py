"""Run trials.

  python -m bteleop.run --scenario C --operator dualsense --gui --participant P01
  python -m bteleop.run --scenario C --surface wall --operator dualsense --gui     # write "ACG" on the board
  python -m bteleop.run --scenario all --surface dome --operator scripted          # every method, headless

Methods: baseline, A, B, C (paper), X, Xfixed, Xoracle (extension); groups: paper, extension, all.
Surfaces: plate, slope, cylinder, dome, wall.
Each run writes results/<participant or stamp>/<surface>_<method>_<n>.csv and .png, plus summary.csv.
"""
import argparse
import csv
import json
import os
import time

from .config import Config
from .experiment.metrics import metrics
from .experiment.plots import comparison, dashboard
from .experiment.scenarios import DESCRIPTION, EXTENSION, METHODS, PAPER
from .experiment.trial import run_trial
from .sim.surfaces import SURFACES

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def make_device(args, cfg, haptic):
    if args.operator == "dualsense":
        from .devices.dualsense import DualSense
        return DualSense(cfg.haptic, haptics_on=haptic)
    if args.operator == "gamepad":
        from .devices.gamepad import Gamepad
        return Gamepad(cfg.haptic, haptics_on=haptic)
    if args.operator == "keyboard":
        from .devices.operators import Keyboard
        return Keyboard(cfg)
    from .devices.operators import Scripted
    return Scripted(cfg, push=args.push, reactive=args.operator == "reactive", seed=args.seed)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="C", help="method, or paper | extension | all")
    ap.add_argument("--surface", default="plate", choices=list(SURFACES))
    ap.add_argument("--operator", default="scripted", choices=["scripted", "reactive", "keyboard", "dualsense", "gamepad"],
                    help="gamepad = generic XInput pad (Xbox, 8BitDo): rumble but no trigger resistance, for testing")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--hud", action="store_true", help="text readout in the GUI (practice only)")
    ap.add_argument("--view", default="all", choices=["all", "side", "wide", "top", "behind"],
                    help="close-up next to the overview; all = 2x2 grid (Triangle / V cycles)")
    ap.add_argument("--inset", default="window", choices=["window", "panel", "off"],
                    help="close-up: own resizable window at the top right (opencv-python), PyBullet's pane, or off")
    ap.add_argument("--force", default="estimated", choices=["estimated", "ideal"],
                    help="force the controller uses: joint-torque estimate (default) or PyBullet contact")
    ap.add_argument("--participant", default=None, help="results folder name, e.g. P01")
    ap.add_argument("--timeout", type=float, default=None, help="trial time limit [s]")
    ap.add_argument("--push", type=float, default=1.0, help="scripted R2 travel 0..1 (1 = 20 mm past the setpoint)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--vib-pattern", action=argparse.BooleanOptionalAction, default=True,
                    help="pad rumble as a pattern (soft hum -> thumps -> solid buzz); --no-vib-pattern = amplitude only")
    args = ap.parse_args()

    names = {"all": PAPER + EXTENSION, "paper": PAPER, "extension": EXTENSION}.get(args.scenario, [args.scenario])
    for n in names:
        if n not in METHODS:
            ap.error(f"unknown method {n}; choose from {list(METHODS)}")
    outdir = os.path.join(ROOT, "results", args.participant or time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(outdir, exist_ok=True)
    gui = args.gui or args.operator in ("keyboard",)
    device, summary, results = None, [], []
    try:
        for name in names:
            cfg = Config()
            cfg.sim.surface = args.surface
            cfg.haptic.vib_pattern = args.vib_pattern
            L = SURFACES[args.surface](0.0).length
            if args.timeout:
                cfg.task.timeout_s = args.timeout
            elif args.operator in ("scripted", "reactive"):
                cfg.task.timeout_s = 15.0 + L / 0.025              # scripted moves at ~30 mm/s
            else:
                cfg.task.timeout_s = max(40.0, 20.0 + L / 0.02)     # humans: at least 2 cm/s
            if device is None or args.operator in ("scripted", "reactive"):
                device = make_device(args, cfg, METHODS[name][1])
            if hasattr(device, "haptics_on"):
                device.haptics_on = METHODS[name][1]
            print(f"[run] {name} on {args.surface}: {DESCRIPTION[name]}")
            rows, info = run_trial(cfg, name, device, gui=gui, hud=args.hud, force_source=args.force, view=args.view, inset=args.inset)
            while rows is None:
                print(f"[run] {name}: reset, restarting the trial")
                rows, info = run_trial(cfg, name, device, gui=gui, hud=args.hud, force_source=args.force, view=args.view, inset=args.inset)
            tag = f"{args.surface}_{name}"
            if not rows:
                print(f"[run] {name}: nothing was logged, no files written")
                continue
            k = 1 + sum(f.startswith(tag + "_") and f.endswith(".csv") for f in os.listdir(outdir))
            stem = os.path.join(outdir, f"{tag}_{k}")
            with open(stem + ".csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            m = metrics(rows, cfg, info)
            m["trial"] = k
            dashboard(rows, cfg, f"{name} on {args.surface} ({info['operator']}, force {info['force_source']}): "
                                 f"{'PASS' if m['success'] else 'FAIL ' + m['fail_reason']}", stem + ".png")
            summary.append(m)
            results.append((name, rows))
            print(f"[run] {name:8s} {'PASS' if m['success'] else 'FAIL'}  peak {m['fn_peak']} N  mean "
                  f"{m['fn_mean']} N  loss {m['contact_loss_max_s']} s  coverage {m['coverage_pct']} %  "
                  f"path err {m['path_err_rms_mm']} mm  force-est RMS err {m['force_est_rms_err']} N  "
                  f"{m['fail_reason']}")
    finally:
        if device is not None:
            device.close()
    if summary:
        path = os.path.join(outdir, "summary.csv")
        new = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0]))
            if new:
                w.writeheader()
            w.writerows(summary)
        with open(os.path.join(outdir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=1)
        if len(results) > 1:
            comparison(results, Config(), os.path.join(outdir, "comparison.png"))
        print("[run] saved to", outdir)


if __name__ == "__main__":
    main()
