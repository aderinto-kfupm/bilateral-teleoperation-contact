"""Shared machinery for the four user-study scripts (study1_... to study4_...).

One session = one participant doing one study:
  1. consent + short background questions (asked once per participant, saved in participant.json)
  2. the task story and the controls are shown
  3. for every condition, in a participant-specific counterbalanced order (Williams design):
       1 practice trial, then --trials scored trials, then a short questionnaire (1-7 scales)
  4. final questions: which condition they would choose for a real job, free comments

The participant sees only "Condition 1, 2, 3 ..."; the mapping to methods (baseline, A, B, C, X, ...) is
in session.json. Every trial is logged at 240 Hz and scored on the TRUE contact force (bteleop.experiment.metrics).

Output (never committed): user-studies/results/<participant>/<study>/
    participant.json   background answers          trials.csv          one row of metrics per trial
    questionnaire.csv  1-7 ratings per condition   <surface>_<method>_<trial>.csv/.png  full trace + dashboard
    session.json       order, settings, git revision, final answers

Run from anywhere:   python study1_panel_inspection.py --participant P01
No pad:              add --operator keyboard           Test the whole flow with no person: add --dry-run
With the launcher:   python study_ui.py (or launch_studies.bat) starts these scripts with --ui, so that every question
                     is asked on screen instead of in the terminal (see study_ui.py).
"""
import argparse
import csv
import json
import random
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src" / "bteleop" / "src"))      # works without `pip install -e src/bteleop`

try:
    from bteleop.config import Config
    from bteleop.experiment.metrics import metrics
    from bteleop.experiment.plots import dashboard
    from bteleop.experiment.scenarios import DESCRIPTION, METHODS
    from bteleop.experiment.trial import run_trial
    from bteleop.sim.surfaces import SURFACES
except ImportError as e:                                              # pragma: no cover
    raise SystemExit(f"[study] {e}. Activate the environment that has pybullet, numpy and matplotlib "
                     "(see src/bteleop/README.md, 'Install').") from e

RESULTS = HERE / "results"                                            # the real data: DualSense sessions only
RESULTS_TEST = HERE / "results_test"                                  # any other controller: testing, never analysed
UI_TAG = "@@UI "                                                      # prefix of the lines study_ui.py understands

CONTROLS = {
    "dualsense": """Left stick   : slide the probe as you see it: right = right, up = away from you
Right stick  : lower / raise the probe (use it to approach the surface)
R2 trigger   : press INTO the surface (the further you pull, the harder you push)
Triangle     : change the close-up camera view
Options      : start the trial again          Circle : finish the trial""",
    "gamepad": """Left stick   : slide the probe as you see it: right = right, up = away from you
Right stick  : lower / raise the probe (use it to approach the surface)
RT trigger   : press INTO the surface (the further you pull, the harder you push)
Y            : change the close-up camera view
Start        : start the trial again          B : finish the trial""",
    "keyboard": """Arrow keys   : slide the probe as you see it: right = right, up = away from you
Page Down/Up : lower / raise the probe (use it to approach the surface)
S / W        : press INTO the surface more / less (10 % per press)
V            : change the close-up camera view
R            : start the trial again          Q : finish the trial""",
}
END_RESET = {"dualsense": ("Circle", "Options"), "gamepad": ("B", "Start"), "keyboard": ("Q", "R")}   # button names in hints

# 1-7 ratings after every condition. (key, text, only asked when the condition renders haptic cues)
ITEMS = [
    ("mental", "How mentally demanding was the task?  (1 = very low, 7 = very high)", False),
    ("effort", "How hard did you have to work to reach your level of performance?  (1 = very little, 7 = very much)", False),
    ("frustration", "How frustrated, stressed or annoyed did you feel?  (1 = not at all, 7 = extremely)", False),
    ("performance", "How successful do you think you were?  (1 = failed, 7 = perfect)", False),
    ("force_aware", "I could tell how hard the probe was pressing.  (1 = disagree, 7 = agree)", False),
    ("confidence", "I was confident that I was not pressing too hard.  (1 = disagree, 7 = agree)", False),
    ("trigger_control", "How far I pulled R2 felt like it controlled how much force was applied.  (1 = disagree, 7 = agree)", False),
    ("vib_changes", "The vibration felt different when I pressed harder.  (1 = disagree, 7 = agree)", True),
    ("cue_helpful", "The vibration and trigger resistance helped me do the task.  (1 = disagree, 7 = agree)", True),
]


@dataclass
class Study:
    key: str            # "s1" ... "s4"
    title: str
    surface: str        # bteleop surface
    conditions: list    # methods (bteleop.experiment.scenarios.METHODS keys)
    story: str          # the real-world situation, read to the participant
    task: str           # how to do it, in plain words
    tests: str          # what the study is about (experimenter only)
    objective: str = ""         # the goal, one clear sentence (shown in the briefing and before every trial)
    fail_force: str = ""        # the four ways to fail, in the scenario's words (same rules the scoring applies)
    fail_contact: str = ""
    fail_path: str = ""
    fail_end: str = ""          # may contain {limit}: the time limit in seconds


def condition_order(conditions, index):
    """Williams design: every condition appears once per position and follows every other equally often
    (even n: n orders; odd n: 2n orders). index = participant number - 1."""
    n = len(conditions)
    first, lo, hi = [0], 1, n - 1
    while len(first) < n:
        first.append(lo)
        lo += 1
        if len(first) < n:
            first.append(hi)
            hi -= 1
    rows = [[(c + i) % n for c in first] for i in range(n)]
    if n % 2:
        rows += [r[::-1] for r in rows]
    return [conditions[j] for j in rows[index % len(rows)]]


def participant_index(pid):
    digits = re.sub(r"\D", "", pid)
    return int(digits) - 1 if digits else sum(map(ord, pid))


# ---------------------------------------------------------------------------------------------------- objectives and results
# The four rules the scoring applies (bteleop.experiment.metrics), in the scenario's words from the Study.
RULE_OK = dict(force="Your pressure stayed under 20 N.",
               contact="You never lost contact for more than 1 second.",
               path="You covered at least 90 % of the line.",
               end="You reached the FINISH flag in time.")
RULE_NAMES = {"force": "Pressure", "contact": "Contact", "path": "Coverage", "end": "Finish"}


def time_limit(study, timeout=None):
    """The time limit a person gets [s] (the same formula as trial_cfg, without the scripted operator's pace)."""
    return int(round(timeout or max(40.0, 20.0 + SURFACES[study.surface](0.0).length / 0.02)))


def briefing_payload(study, operator="dualsense", timeout=None):
    """What the participant reads before the study: situation, objective, how, and the ways to fail."""
    fails = [study.fail_force, study.fail_contact, study.fail_path, study.fail_end.format(limit=time_limit(study, timeout))]
    situation = study.story.removeprefix("SCENARIO: ")
    how = study.task
    if any(METHODS[c][0].force_track for c in study.conditions):
        how += " When the robot handles the pressing, the trigger does nothing and you feel no vibration."
    return dict(title=study.title, image=study.surface, situation=situation[:1].upper() + situation[1:],
                objective=study.objective, how=how, fails=[f for f in fails if f],
                controls=CONTROLS.get(operator, CONTROLS["dualsense"]))


def result_payload(study, m, practice, timeout=None):
    """The outcome of one trial as a checklist of the same rules, for the participant (no numbers, no method names)."""
    reason = m["fail_reason"]
    bad = dict(force="peak force" in reason, contact="contact lost" in reason or "no contact" in reason,
               path="coverage" in reason, end="timeout" in reason or "ended before" in reason)
    texts = dict(force=study.fail_force, contact=study.fail_contact, path=study.fail_path,
                 end="You stopped early or ran out of time before the FINISH flag.")
    rules = [dict(key=k, name=RULE_NAMES[k], ok=not bad[k], text=RULE_OK[k] if not bad[k] else texts[k]) for k in RULE_OK]
    if "joint limit" in reason:
        rules.append(dict(key="arm", name="Robot arm", ok=False, text="The robot arm was stretched to the limit of its reach: move more gently."))
    ok = bool(m["success"])
    return dict(passed=ok, practice=practice, rules=rules,
                title=("Practice: " if practice else "") + ("trial passed" if ok else "trial failed"),
                time=f"Time used: {m['time_s']:.0f} s of {time_limit(study, timeout)} s")


# ---------------------------------------------------------------------------------------------------- how questions are asked
# A form item is a dict: key, label, kind = "scale" (whole number lo..hi) | "choice" (one of choices) | "text" (free, optional).
def scale(key, label, lo, hi):
    return dict(key=key, label=label, kind="scale", lo=lo, hi=hi)


class ConsoleIO:
    """Questions in the terminal (the default)."""

    def status(self, text):
        print(f"\n{text}")

    def info(self, title, text, button="Continue", mono=""):
        print(f"\n--- {title} ---\n{text}" + (f"\n\n{mono}" if mono else "") + "\n")
        input(f"  [{button}] press Enter... ")

    def confirm(self, text):
        return input(f"  {text} [y/n]: ").strip().lower() == "y"

    def briefing(self, b, button="I understand: start"):
        print(f"\n=== {b['title']} ===\nTHE SITUATION\n{b['situation']}\n\nYOUR OBJECTIVE\n{b['objective']}\n\nHOW\n{b['how']}\n\n"
              "YOU FAIL IF\n" + "\n".join(f"  x {f}" for f in b["fails"]) + f"\n\nCONTROLS\n{b['controls']}\n")
        input(f"  [{button}] press Enter... ")

    def result(self, r, button="Continue"):
        print(f"\n--- {r['title'].upper()} ---\n" + "\n".join(f"  [{'ok' if x['ok'] else 'X '}] {x['text']}" for x in r["rules"])
              + f"\n  {r['time']}")
        input(f"  [{button}] press Enter... ")

    def form(self, title, items):
        print(f"\n--- {title} ---")
        out = {}
        for it in items:
            if it["kind"] == "scale":
                while True:
                    s = input(f"  {it['label']} [{it['lo']}-{it['hi']}]: ").strip()
                    if s.isdigit() and it["lo"] <= int(s) <= it["hi"]:
                        out[it["key"]] = int(s)
                        break
                    print(f"    please type a whole number from {it['lo']} to {it['hi']}")
            elif it["kind"] == "choice":
                s = input(f"  {it['label']} [{'/'.join(it['choices'])}]: ").strip().lower()
                out[it["key"]] = s if s in it["choices"] else it["choices"][0]
            else:
                out[it["key"]] = input(f"  {it['label']} (Enter to skip): ").strip()
        return out


class AutoIO:
    """No person: consent given, random ratings (a seeded generator), no waiting. Used by --dry-run."""

    def __init__(self, rng):
        self.rng = rng

    def status(self, text):
        pass

    def info(self, title, text, button="Continue", mono=""):
        pass

    def confirm(self, text):
        return True

    def briefing(self, b, button="I understand: start"):
        pass

    def result(self, r, button="Continue"):
        pass

    def form(self, title, items):
        out = {}
        for it in items:
            out[it["key"]] = (self.rng.randint(it["lo"], it["hi"]) if it["kind"] == "scale"
                              else it["choices"][0] if it["kind"] == "choice" else "")
        return out


class JsonIO:
    """Questions on screen: each request is one line `@@UI {json}` on stdout, the launcher (study_ui.py) shows it and
    answers with one JSON line on stdin. {"abort": true} (or a closed stdin) stops the session cleanly so that the pad
    is released. Everything else the script prints is shown in the launcher's log."""

    def __init__(self):
        self.n = 0

    def _send(self, kind, **payload):
        self.n += 1
        print(UI_TAG + json.dumps(dict(id=self.n, kind=kind, **payload)), flush=True)
        return self.n

    def _ask(self, kind, **payload):
        n = self._send(kind, **payload)
        while True:
            line = sys.stdin.readline()
            if not line:
                raise SystemExit("[study] launcher closed: session stopped")
            try:
                reply = json.loads(line)
            except ValueError:
                continue
            if reply.get("abort"):
                raise SystemExit("[study] stopped by the experimenter")
            if reply.get("id") == n:
                return reply.get("value")

    def status(self, text):
        self._send("status", text=text)

    def info(self, title, text, button="Continue", mono=""):
        self._ask("info", title=title, text=text, button=button, mono=mono)

    def confirm(self, text):
        return bool(self._ask("confirm", text=text))

    def briefing(self, b, button="I understand: start"):
        self._ask("briefing", button=button, **b)

    def result(self, r, button="Continue"):
        self._ask("result", button=button, **r)

    def form(self, title, items):
        return self._ask("form", title=title, items=items)


def git_rev():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, text=True,
                                       stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "unknown"


def append_csv(path, row):
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def make_device(args, cfg, seed):
    if args.operator == "dualsense":
        from bteleop.devices.dualsense import DualSense
        cfg.haptic.vib_pattern = args.vib_pattern
        return DualSense(cfg.haptic, haptics_on=True)
    if args.operator == "gamepad":
        from bteleop.devices.gamepad import Gamepad
        cfg.haptic.vib_pattern = args.vib_pattern
        return Gamepad(cfg.haptic, haptics_on=True)
    if args.operator == "keyboard":
        from bteleop.devices.operators import Keyboard
        return Keyboard(cfg)
    from bteleop.devices.operators import Scripted
    return Scripted(cfg, push=1.0, reactive=True, seed=seed)


def trial_cfg(study, practice, args):
    cfg = Config()
    cfg.sim.surface = study.surface
    L = SURFACES[study.surface](0.0).length
    cfg.task.timeout_s = args.timeout or max(40.0, 20.0 + L / 0.02)
    if practice:
        cfg.task.timeout_s = max(cfg.task.timeout_s, 60.0)
    if args.operator == "scripted":                                   # no person: the scripted operator's own pace
        cfg.task.timeout_s = 15.0 + L / 0.025
    return cfg


def run_one(study, args, outdir, device, name, block, label, practice, seed):
    cfg = trial_cfg(study, practice, args)
    scripted = args.operator == "scripted"
    dev = make_device(args, cfg, seed) if scripted else device
    if hasattr(dev, "haptics_on"):
        dev.haptics_on = METHODS[name][1]
    resets = 0
    while True:
        rows, info = run_trial(cfg, name, dev, gui=not args.headless, hud=False, view="all", inset="window")
        if rows is not None:
            break
        resets += 1
        print(f"[study] reset ({resets}), restarting the trial")
    if scripted:
        dev.close()
    if not rows:
        print("[study] nothing was logged for this trial")
        return None
    stem = outdir / f"{study.surface}_{name}_{label}"
    with open(str(stem) + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    m = metrics(rows, cfg, info)
    dashboard(rows, cfg, f"{name} on {study.surface} ({label}): {'PASS' if m['success'] else 'FAIL ' + m['fail_reason']}",
              str(stem) + ".png")
    row = dict(participant=args.participant, study=study.key, block=block, condition=name, trial=label,
               practice=int(practice), resets=resets, **m)
    if not practice:
        append_csv(outdir / "trials.csv", row)
    print(f"[study] {label:8s} {'PASS' if m['success'] else 'FAIL'}  peak {m['fn_peak']} N  time {m['time_s']} s  "
          f"coverage {m['coverage_pct']} %  path err {m['path_err_rms_mm']} mm  {m['fail_reason']}")
    return m


def background(pdir, io):
    path = pdir / "participant.json"
    if path.exists():
        return
    if not io.confirm("Has the participant read the information sheet and agreed to take part? "
                      "(Answers are stored under the participant ID only, no names.)"):
        raise SystemExit("[study] no consent: session not started")
    ans = io.form("About you", [
        scale("gamepad", "Experience with game controllers (1 = none, 5 = daily)", 1, 5),
        scale("robots", "Experience with robots, haptics or teleoperation (1 = none, 5 = expert)", 1, 5),
        dict(key="hand", label="Dominant hand", kind="choice", choices=["right", "left"])])
    info = dict(consent=True, **ans, date=time.strftime("%Y-%m-%d %H:%M"))
    path.write_text(json.dumps(info, indent=1))


def questionnaire(study, args, outdir, name, block, io):
    haptic = METHODS[name][1]
    items = [scale(k, text, 1, 7) for k, text, haptic_only in ITEMS if haptic or not haptic_only]
    items.append(dict(key="comment", label="Anything you noticed about this condition?", kind="text"))
    ans = io.form(f"Condition {block}: please rate this condition", items)
    row = dict(participant=args.participant, study=study.key, block=block, condition=name)
    for k, _, haptic_only in ITEMS:
        row[k] = ans.get(k, "") if (haptic or not haptic_only) else ""
    row["comment"] = ans.get("comment", "")
    append_csv(outdir / "questionnaire.csv", row)


def run_study(study):
    ap = argparse.ArgumentParser(description=f"{study.title}\n\n{__doc__}", formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--participant", required=True, help="e.g. P01 (the number sets the condition order)")
    ap.add_argument("--operator", default="dualsense", choices=["dualsense", "gamepad", "keyboard", "scripted"],
                    help="gamepad = generic Xbox-style/8BitDo pad (rumble, no trigger resistance): testing only")
    ap.add_argument("--trials", type=int, default=2, help="scored trials per condition (default 2)")
    ap.add_argument("--no-practice", action="store_true", help="skip the practice trial before each condition")
    ap.add_argument("--vib-pattern", action=argparse.BooleanOptionalAction, default=True,
                    help="rumble as a pattern (soft hum, thumps, solid buzz); --no-vib-pattern = amplitude only. "
                         "Use the same setting for every participant of a study")
    ap.add_argument("--timeout", type=float, default=None, help="trial time limit [s] (default: from the path length)")
    ap.add_argument("--dry-run", action="store_true",
                    help="no person, no window: scripted operator and random questionnaire answers (tests the flow)")
    ap.add_argument("--headless", action="store_true", help="no PyBullet window (only useful with --operator scripted)")
    ap.add_argument("--ui", action="store_true", help="ask every question on screen through study_ui.py (set by the launcher)")
    ap.add_argument("--out", default=None, help="results root (default: user-studies/results for the DualSense, "
                    "user-studies/results_test for any other controller)")
    args = ap.parse_args()
    if args.dry_run:
        args.operator, args.headless = "scripted", True
    io = (AutoIO(random.Random(participant_index(args.participant))) if args.dry_run
          else JsonIO() if args.ui else ConsoleIO())

    root = Path(args.out) if args.out else (RESULTS if args.operator == "dualsense" else RESULTS_TEST)
    if root == RESULTS_TEST:
        print(f"[study] controller '{args.operator}' is for testing: saved under results_test/, not results/")
    outdir = root / args.participant / study.key
    order = condition_order(study.conditions, participant_index(args.participant))
    done = set()
    if (outdir / "questionnaire.csv").exists():
        with open(outdir / "questionnaire.csv", newline="") as f:
            done = {r["condition"] for r in csv.DictReader(f)}

    print(f"\n=== {study.title} | participant {args.participant} | surface: {study.surface} ===")
    print(f"order: {' -> '.join(order)}   (experimenter only; the participant sees Condition 1..{len(order)})")
    if done:
        print(f"already finished in an earlier session: {sorted(done)} (skipped)")
    device = None if args.operator == "scripted" else make_device(args, Config(), 0)   # fail early if the pad is missing
    outdir.mkdir(parents=True, exist_ok=True)                                           # ... and leave no empty folder then
    try:
        background(outdir.parent, io)
        (outdir / "session.json").write_text(json.dumps(dict(
            study=study.key, title=study.title, participant=args.participant, order=order, surface=study.surface,
            operator=args.operator, trials=args.trials, practice=not args.no_practice, vib_pattern=args.vib_pattern,
            git=git_rev(),
            started=time.strftime("%Y-%m-%d %H:%M:%S"), tests=study.tests,
            methods={n: DESCRIPTION[n] for n in order}), indent=1))

        end, reset = END_RESET.get(args.operator, END_RESET["dualsense"])
        brief = briefing_payload(study, args.operator, args.timeout)
        reminder = (study.objective + "\n\nYou fail if:\n" + "\n".join("  x " + f for f in brief["fails"])) if study.objective else study.task
        io.briefing(brief)
        for b, name in enumerate(order, 1):
            if name in done:
                continue
            head = f"Condition {b} of {len(order)}"
            if not args.no_practice:
                io.info(f"{head}: practice", "This trial is not scored: take your time and try the surface.\n\n" + reminder,
                        button="Start practice trial")
                io.status(f"{head}, practice trial in progress. {end} ends the trial, {reset} restarts it.")
                m = run_one(study, args, outdir, device, name, b, "practice", True, seed=100 * b)
                if m:
                    io.result(result_payload(study, m, True, args.timeout))
            for t in range(1, args.trials + 1):
                io.info(f"{head}: trial {t} of {args.trials}", reminder, button="Start trial")
                io.status(f"{head}, trial {t} of {args.trials} in progress. {end} ends the trial, {reset} restarts it.")
                m = run_one(study, args, outdir, device, name, b, f"t{t}", False, seed=100 * b + t)
                if m:
                    io.result(result_payload(study, m, False, args.timeout))
            io.status(f"{head}: questionnaire")
            questionnaire(study, args, outdir, name, b, io)
            if b < len(order):
                io.info("Short break", "Well done. Take a moment before the next condition.", button="Next condition")

        n = len(order)
        ans = io.form("Final questions", [
            scale("pick", f"Which condition would you choose for a real job? (Condition number, 1-{n})", 1, n),
            scale("comfort", f"Which condition was the most comfortable? (Condition number, 1-{n})", 1, n),
            dict(key="comments", label="Any other comments, problems or suggestions", kind="text")])
    finally:
        if device is not None:
            device.close()

    final = dict(pick=ans["pick"], comfort=ans["comfort"], comments=ans["comments"] or ("dry run" if args.dry_run else ""))
    final["pick_method"] = order[final["pick"] - 1]
    final["comfort_method"] = order[final["comfort"] - 1]
    meta = json.loads((outdir / "session.json").read_text())
    meta.update(final=final, finished=time.strftime("%Y-%m-%d %H:%M:%S"))
    (outdir / "session.json").write_text(json.dumps(meta, indent=1))
    io.status("Thank you!")
    print(f"\nThank you. Everything was saved in {outdir}")
