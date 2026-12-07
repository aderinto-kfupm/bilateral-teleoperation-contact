"""Launcher for the user studies: pick the study, type the participant ID, press Start. Consent, background questions,
the 1-7 ratings and the "press Start" prompts are shown on screen instead of in the terminal.

    python study_ui.py                      (or double-click launch_studies.bat)
    python study_ui.py --selftest           automated check of the launcher with a scripted operator (no person, no pad)

How it works: the launcher starts the normal study script (study1_... to study4_...) as a subprocess with --ui. The script
sends each question as one line `@@UI {json}`; the launcher shows it and answers with one JSON line. Everything else the
script prints goes to the log (hidden by default: it names the method, so keep it hidden while a participant can see the
screen). The PyBullet window and the close-up window open as usual. Data are written exactly as with the terminal version.
"""
import argparse
import importlib
import importlib.util
import json
import os
import queue
import re
import subprocess
import sys
import tempfile
import threading
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
PKG = HERE.parent
LOGO = PKG / "shared" / "figures" / "kfupm_logo.png"
BTELEOP = PKG / "src" / "bteleop"
SCRIPTS = ["study1_panel_inspection", "study2_curved_part", "study3_dome_polishing", "study4_wall_marking"]
UI_TAG = "@@UI "

GREEN, DARK, LIGHT, MID, BG = "#337F41", "#1F5130", "#E3EFE6", "#9CC5A4", "#F7FAF8"
AMBER, RED, GREY = "#B7791F", "#B03A2E", "#5A665D"
FONT = ("Segoe UI", 11)
FONT_B = ("Segoe UI", 11, "bold")
H1 = ("Segoe UI", 19, "bold")
MONO = ("Consolas", 10)
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
NEW_CONSOLE = getattr(subprocess, "CREATE_NEW_CONSOLE", 0)


def env_status():
    return {m: importlib.util.find_spec(m) is not None for m in ("pybullet", "numpy", "matplotlib", "pydualsense", "cv2")}


def load_studies():
    """[(script name, Study)] from the study scripts (single source of truth), and an error text if that failed."""
    out = []
    for s in SCRIPTS:
        try:
            out.append((s, importlib.import_module(s).STUDY))
        except BaseException as e:                       # study_common exits with a message if pybullet etc. is missing
            return out, str(e) or repr(e)
    return out, None


def grab_own_window(root):
    """A picture of this Tk window alone (Windows PrintWindow), so that nothing in front of it can end up in a screenshot."""
    import ctypes
    from ctypes import wintypes

    from PIL import Image
    user, gdi = ctypes.windll.user32, ctypes.windll.gdi32
    hwnd = user.GetParent(root.winfo_id()) or root.winfo_id()
    rect = wintypes.RECT()
    user.GetWindowRect(hwnd, ctypes.byref(rect))
    w, h = rect.right - rect.left, rect.bottom - rect.top

    class Header(ctypes.Structure):
        _fields_ = [("size", ctypes.c_uint32), ("width", ctypes.c_int32), ("height", ctypes.c_int32), ("planes", ctypes.c_uint16),
                    ("bits", ctypes.c_uint16), ("compression", ctypes.c_uint32), ("image", ctypes.c_uint32), ("xppm", ctypes.c_int32),
                    ("yppm", ctypes.c_int32), ("used", ctypes.c_uint32), ("important", ctypes.c_uint32)]
    hdc = user.GetWindowDC(hwnd)
    mem = gdi.CreateCompatibleDC(hdc)
    bmp = gdi.CreateCompatibleBitmap(hdc, w, h)
    gdi.SelectObject(mem, bmp)
    user.PrintWindow(hwnd, mem, 2)                                       # 2 = PW_RENDERFULLCONTENT
    header = Header(ctypes.sizeof(Header), w, -h, 1, 32, 0, 0, 0, 0, 0, 0)
    buf = ctypes.create_string_buffer(w * h * 4)
    gdi.GetDIBits(mem, bmp, 0, h, buf, ctypes.byref(header), 0)
    gdi.DeleteObject(bmp)
    gdi.DeleteDC(mem)
    user.ReleaseDC(hwnd, hdc)
    return Image.frombuffer("RGBA", (w, h), buf, "raw", "BGRA", 0, 1).convert("RGB")


def open_path(path):
    path = Path(path)
    path.mkdir(parents=True, exist_ok=True)
    if sys.platform.startswith("win"):
        os.startfile(path)                               # noqa: S606
    else:
        subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", str(path)])


class App:
    def __init__(self, root, results_root, selftest=False, shots=None):
        self.root, self.results = root, Path(results_root)
        self.results_test = self.results if selftest else HERE / "results_test"   # non-DualSense sessions: testing only
        self.selftest, self.shots = selftest, shots
        self.studies, self.err = load_studies()
        self.env = env_status()
        self.proc, self.pending, self.current = None, None, None
        self.q, self.log_lines = queue.Queue(), deque(maxlen=60)
        self.prompts, self.mode, self.stopping, self.outcome = 0, None, False, None
        self.operator = "dualsense"
        self.keep = []                                                  # references to images shown in the cards
        root.title("KFUPM user studies: bilateral teleoperation")
        w, h = min(960, root.winfo_screenwidth() - 40), min(820, root.winfo_screenheight() - 90)
        root.geometry(f"{w}x{h}+20+20")
        root.minsize(min(760, w), min(560, h))
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.header()
        self.body = tk.Frame(root, bg=BG)
        self.body.pack(fill="both", expand=True, padx=18, pady=(10, 14))
        self.setup_page = self.build_setup()
        self.session_page = self.build_session()
        self.show("setup")
        root.after(40, self.poll)

    # ------------------------------------------------------------------------------------------ pages
    def header(self):
        bar = tk.Frame(self.root, bg=GREEN, height=70)
        bar.pack(fill="x")
        bar.pack_propagate(False)
        tk.Label(bar, text="User studies", bg=GREEN, fg="white", font=("Segoe UI", 20, "bold")).pack(side="left", padx=18)
        tk.Label(bar, text="Bilateral teleoperation for safe surface-contact tasks", bg=GREEN, fg=LIGHT, font=FONT).pack(side="left")
        try:
            self.logo = tk.PhotoImage(file=str(LOGO)).subsample(5, 5)
            tk.Label(bar, image=self.logo, bg=GREEN).pack(side="right", padx=14)
        except tk.TclError:
            pass

    def show(self, name):
        for p in (self.setup_page, self.session_page):
            p.pack_forget()
        (self.setup_page if name == "setup" else self.session_page).pack(fill="both", expand=True)

    def button(self, parent, text, cmd, primary=False, **kw):
        return tk.Button(parent, text=text, command=cmd, font=FONT_B if primary else FONT, relief="flat", cursor="hand2",
                         bg=GREEN if primary else LIGHT, fg="white" if primary else DARK, activebackground=DARK if primary else MID,
                         activeforeground="white" if primary else DARK, disabledforeground="#CFE3D3" if primary else GREY,
                         padx=18, pady=8, **kw)

    def build_setup(self):
        f = tk.Frame(self.body, bg=BG)
        names = [s.title for _, s in self.studies]
        self.study_var, self.pid_var = tk.StringVar(value=names[0] if names else ""), tk.StringVar()
        self.op_var, self.trials_var = tk.StringVar(value="dualsense"), tk.IntVar(value=2)
        self.practice_var, self.vib_var = tk.BooleanVar(value=True), tk.BooleanVar(value=True)
        self.surface_var, self.assist_var = tk.StringVar(value="plate"), tk.BooleanVar(value=True)
        self.limit_var, self.hold_var = tk.BooleanVar(value=True), tk.BooleanVar(value=False)
        self.haptics_var = tk.BooleanVar(value=True)
        self.hint_var, self.story_var = tk.StringVar(), tk.StringVar()
        row = 0

        def label(text, r, **kw):
            tk.Label(f, text=text, bg=BG, fg=DARK, font=FONT_B, anchor="w", **kw).grid(row=r, column=0, sticky="nw", pady=(8, 2))

        label("Study", row)
        cb = ttk.Combobox(f, textvariable=self.study_var, values=names, state="readonly", font=FONT, width=46)
        cb.grid(row=row, column=1, sticky="w", pady=(8, 2))
        cb.bind("<<ComboboxSelected>>", self.refresh)
        row += 1
        tk.Label(f, textvariable=self.story_var, bg=LIGHT, fg="black", font=("Segoe UI", 10), wraplength=600, justify="left",
                 padx=10, pady=8).grid(row=row, column=0, columnspan=3, sticky="ew", pady=(2, 6))
        row += 1
        label("Participant ID", row)
        idrow = tk.Frame(f, bg=BG)
        idrow.grid(row=row, column=1, sticky="w", pady=(8, 2))
        tk.Entry(idrow, textvariable=self.pid_var, font=FONT, width=12).pack(side="left", padx=(8, 0))
        self.button(idrow, "Next free ID", self.next_id).pack(side="left", padx=8)
        self.pid_var.trace_add("write", self.refresh)
        row += 1
        tk.Label(f, textvariable=self.hint_var, bg=BG, fg=GREY, font=("Segoe UI", 10), wraplength=640, justify="left").grid(
            row=row, column=0, columnspan=3, sticky="w")
        row += 1
        label("Controller", row)
        opf = tk.Frame(f, bg=BG)
        opf.grid(row=row, column=1, sticky="w", pady=(8, 2))
        for text, val in (("PS5 DualSense", "dualsense"), ("Gamepad test (8BitDo / Xbox)", "gamepad"), ("Keyboard", "keyboard")):
            tk.Radiobutton(opf, text=text, variable=self.op_var, value=val, bg=BG, font=FONT, activebackground=BG).pack(side="left", padx=(0, 14))
        self.op_var.trace_add("write", self.refresh)
        row += 1
        self.mode_var = tk.StringVar()
        tk.Label(f, textvariable=self.mode_var, bg=BG, fg=AMBER, font=("Segoe UI", 10, "bold"), wraplength=640, justify="left").grid(
            row=row, column=1, columnspan=2, sticky="w")
        row += 1
        label("Options", row)
        of = tk.Frame(f, bg=BG)
        of.grid(row=row, column=1, sticky="w", pady=(8, 2))
        tk.Label(of, text="scored trials per condition", bg=BG, font=FONT).pack(side="left")
        tk.Spinbox(of, from_=1, to=5, textvariable=self.trials_var, width=3, font=FONT).pack(side="left", padx=(6, 16))
        tk.Checkbutton(of, text="practice trial first", variable=self.practice_var, bg=BG, font=FONT, activebackground=BG).pack(side="left")
        row += 1
        tk.Checkbutton(f, text="Vibration pattern: soft hum when touching, thumps when pressing hard, solid buzz when too hard. Use "
                       "the same setting for every participant of a study.", variable=self.vib_var, bg=BG, font=("Segoe UI", 10),
                       activebackground=BG, wraplength=640, justify="left").grid(row=row, column=1, columnspan=2, sticky="w")
        row += 1
        bf = tk.Frame(f, bg=BG)
        bf.grid(row=row, column=0, columnspan=3, sticky="w", pady=(18, 4))
        self.start_btn = self.button(bf, "Start session", self.start, primary=True)
        self.start_btn.pack(side="left", padx=(0, 10))
        self.button(bf, "Preview briefing", self.preview).pack(side="left", padx=4)
        self.button(bf, "Check the pad", self.check_pad).pack(side="left", padx=4)
        self.button(bf, "Test run (no person)", self.test_run).pack(side="left", padx=4)
        row += 1
        bf2 = tk.Frame(f, bg=BG)
        bf2.grid(row=row, column=0, columnspan=3, sticky="w", pady=4)
        self.button(bf2, "Open results folder", lambda: open_path(self.root_for())).pack(side="left", padx=(0, 10))
        self.button(bf2, "Analyze results", self.analyze).pack(side="left", padx=4)
        row += 1
        pf = tk.LabelFrame(f, text="Free practice: try the supports (not study data; uses the controller chosen above)", bg=BG,
                           fg=DARK, font=FONT_B, padx=10, pady=4)
        pf.grid(row=row, column=0, columnspan=3, sticky="ew", pady=(8, 0))
        for k, (text, var) in enumerate((("Help me stay on the line", self.assist_var),
                                         ("Stop me going too deep (10 N limit)", self.limit_var),
                                         ("Hold the pressure for me (5 N, no trigger or vibration)", self.hold_var),
                                         ("Vibration and trigger feedback", self.haptics_var))):
            tk.Checkbutton(pf, text=text, variable=var, bg=BG, font=("Segoe UI", 10), activebackground=BG).grid(
                row=k // 2, column=k % 2, sticky="w", padx=(0, 16))
        go = tk.Frame(pf, bg=BG)
        go.grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 2))
        tk.Label(go, text="surface", bg=BG, font=FONT).pack(side="left")
        ttk.Combobox(go, textvariable=self.surface_var, values=["plate", "slope", "cylinder", "dome", "wall"], state="readonly",
                     font=FONT, width=10).pack(side="left", padx=(6, 12))
        self.practice_btn = self.button(go, "Start free practice", self.start_practice)
        self.practice_btn.pack(side="left")
        row += 1
        self.env_label = tk.Label(f, bg=BG, font=("Segoe UI", 10), anchor="w", justify="left", wraplength=700)
        self.env_label.grid(row=row, column=0, columnspan=3, sticky="w", pady=(14, 0))
        self.refresh_env()
        f.columnconfigure(1, weight=1)
        self.refresh()
        return f

    def refresh_env(self):
        ok = all(self.env[m] for m in ("pybullet", "numpy", "matplotlib"))
        miss = [m for m, v in self.env.items() if not v]
        parts = [f"{m}: {'ok' if v else 'MISSING'}" for m, v in self.env.items()]
        text = "Environment: " + "   ".join(parts)
        if self.err:
            text += f"\nCannot load the studies: {self.err}"
        elif "pydualsense" in miss:
            text += "\nWithout pydualsense only the gamepad test and the keyboard work."
        elif "cv2" in miss:
            text += "\nWithout opencv-python the close-up view appears in PyBullet's own pane."
        self.env_label.configure(text=text, fg=GREEN if ok and not self.err else RED)
        if not ok or self.err:
            self.start_btn.configure(state="disabled")
            self.practice_btn.configure(state="disabled")

    def study(self):
        name = self.study_var.get()
        return next(((s, st) for s, st in self.studies if st.title == name), (None, None))

    def study_ids(self, key):
        ids = []
        root = self.root_for()
        if root.exists():
            for d in root.iterdir():
                m = re.fullmatch(r"P(\d+)", d.name)
                if m and (d / key).exists():
                    ids.append((int(m.group(1)), d.name))
        return sorted(ids)

    def next_id(self):
        _, st = self.study()
        if st:
            ids = self.study_ids(st.key)
            self.pid_var.set("P%02d" % ((ids[-1][0] if ids else 0) + 1))

    def root_for(self, operator=None):
        """Real data (results/) only for the DualSense; any other controller goes to results_test/."""
        return self.results if (operator or self.op_var.get()) == "dualsense" else self.results_test

    def refresh(self, *_):
        _, st = self.study()
        if not st:
            return
        op = self.op_var.get()
        self.mode_var.set("" if op == "dualsense" else
                          "TEST MODE: " + ("no trigger resistance on this pad. " if op == "gamepad" else "no haptic cues. ") +
                          "Saved in results_test/, never mixed with the real data. The live studies use the DualSense.")
        self.story_var.set(st.story)
        pid = self.pid_var.get().strip()
        done = ", ".join(n for _, n in self.study_ids(st.key)) or "none yet"
        text = f"Already started for this study: {done}."
        if re.fullmatch(r"[A-Za-z0-9_-]+", pid):
            from study_common import condition_order, participant_index
            order = condition_order(st.conditions, participant_index(pid))
            text += f"\nCondition order for {pid} (experimenter only): " + "  ->  ".join(order)
        self.hint_var.set(text + "\nGive participants consecutive IDs per study (P01, P02, ...): the number sets the order.")

    def build_session(self):
        f = tk.Frame(self.body, bg=BG)
        top = tk.Frame(f, bg=BG)
        top.pack(fill="x")
        self.title_var, self.status_var = tk.StringVar(), tk.StringVar()
        tk.Label(top, textvariable=self.title_var, bg=BG, fg=GREY, font=("Segoe UI", 10)).pack(side="left")
        self.stop_btn = tk.Button(top, text="Stop session", command=self.stop, font=("Segoe UI", 10), relief="flat", bg="#F3DAD7",
                                  fg=RED, cursor="hand2", padx=10, pady=3)
        self.stop_btn.pack(side="right")
        self.status_lbl = tk.Label(f, textvariable=self.status_var, bg=LIGHT, fg=DARK, font=FONT, anchor="w", padx=10, pady=6,
                                   wraplength=860, justify="left")
        self.prompt = tk.Frame(f, bg=BG)
        self.prompt.pack(fill="both", expand=True)

        def show_status(*_):                                  # no empty coloured bar when there is nothing to say
            if self.status_var.get():
                self.status_lbl.pack(fill="x", pady=(6, 8), before=self.prompt)
            else:
                self.status_lbl.pack_forget()
        self.status_var.trace_add("write", show_status)
        bottom = tk.Frame(f, bg=BG)
        bottom.pack(fill="x", side="bottom")
        self.log_btn = tk.Button(bottom, text="Show log (experimenter only)", command=self.toggle_log, font=("Segoe UI", 9), relief="flat",
                                 bg=BG, fg=GREY, cursor="hand2")
        self.log_btn.pack(anchor="w")
        self.logbox = ScrolledText(bottom, height=9, font=MONO, bg="white", state="normal")
        self.log_shown = False
        return f

    def toggle_log(self, show=None):
        self.log_shown = (not self.log_shown) if show is None else show
        if self.log_shown:
            self.logbox.pack(fill="x", pady=(4, 0))
            self.log_btn.configure(text="Hide log")
            self.logbox.see("end")
        else:
            self.logbox.pack_forget()
            self.log_btn.configure(text="Show log (experimenter only)")

    # ------------------------------------------------------------------------------------------ running a session
    def start(self):
        script, st = self.study()
        pid = self.pid_var.get().strip()
        if not st or not re.fullmatch(r"[A-Za-z0-9_-]+", pid):
            messagebox.showwarning("Participant ID", "Type a participant ID such as P01 (letters, digits, - and _ only).")
            return
        root = self.root_for()
        sess = root / pid / st.key / "session.json"
        if sess.exists() and "finished" in json.loads(sess.read_text()):
            if not messagebox.askyesno("Already finished", f"{pid} has already completed {st.title}.\nRun it again? Finished "
                                       "conditions are skipped, so nothing new is recorded unless you delete that folder."):
                return
        elif (root / pid / st.key / "questionnaire.csv").exists():
            messagebox.showinfo("Resuming", f"{pid} started this study earlier. The conditions already rated are skipped.")
        cmd = [sys.executable, "-u", str(HERE / f"{script}.py"), "--participant", pid, "--operator", self.op_var.get(),
               "--trials", str(self.trials_var.get()), "--ui", "--out", str(root)]
        if not self.practice_var.get():
            cmd.append("--no-practice")
        if not self.vib_var.get():
            cmd.append("--no-vib-pattern")
        self.operator = self.op_var.get()
        self.launch(cmd, f"{st.title}   |   participant {pid}", "Starting... (the simulation window opens in a moment)")

    def start_practice(self):
        if self.proc and self.proc.poll() is None:
            return
        cmd = [sys.executable, "-u", str(HERE / "practice.py"), "--surface", self.surface_var.get(), "--operator", self.op_var.get()]
        for var, flag, when_on in ((self.assist_var, "--path-assist", True), (self.hold_var, "--force-hold", True),
                                   (self.limit_var, "--no-force-limit", False), (self.haptics_var, "--no-haptics", False),
                                   (self.vib_var, "--no-vib-pattern", False)):
            if var.get() == when_on:
                cmd.append(flag)
        self.operator = self.op_var.get()
        self.launch(cmd, "Free practice", "")
        self.mode = "practice"
        end, restart = {"gamepad": ("B", "Start"), "keyboard": ("Q", "R")}.get(self.operator, ("Circle", "Options"))
        self.big("Free practice running", f"Use the controller and the simulation window.\n\n{end} ends it, {restart} restarts it.")
        self.root.iconify()

    def test_run(self):
        script, st = self.study()
        if not st:
            return
        cmd = [sys.executable, "-u", str(HERE / f"{script}.py"), "--participant", "P99", "--dry-run", "--trials", "1",
               "--no-practice", "--out", str(HERE / "_dryrun")]
        self.operator = "scripted"
        self.launch(cmd, f"Test run of {st.title}", "Test run: a scripted operator, no window, random answers. About a minute. "
                    "Nothing is saved under results/.", show_log=True)

    def launch(self, cmd, title, status, show_log=False):
        if self.proc and self.proc.poll() is None:
            return
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        self.proc = subprocess.Popen(cmd, cwd=str(HERE), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, encoding="utf-8", errors="replace", env=env, creationflags=NO_WINDOW)
        threading.Thread(target=self.pump, args=(self.proc,), daemon=True).start()
        self.pending, self.stopping, self.mode = None, False, "test" if show_log else "session"
        self.logbox.delete("1.0", "end")
        self.log_lines.clear()
        self.title_var.set(title)
        self.status_var.set(status)
        self.stop_btn.configure(state="normal")
        self.toggle_log(show_log)
        self.big("Please wait...", "")
        self.show("session")

    def pump(self, proc):
        for line in proc.stdout:
            self.q.put(line.rstrip("\r\n"))
        self.q.put(None)

    def poll(self):
        try:
            while True:
                line = self.q.get_nowait()
                if line is None:
                    self.finished()
                elif line.startswith(UI_TAG):
                    self.handle(json.loads(line[len(UI_TAG):]))
                else:
                    self.log_lines.append(line)
                    self.logbox.insert("end", line + "\n")
                    self.logbox.see("end")
        except queue.Empty:
            pass
        self.root.after(40, self.poll)

    def reply(self, value=None, abort=False):
        if self.proc and self.proc.poll() is None:
            try:
                msg = {"abort": True} if abort else {"id": self.pending, "value": value}
                self.proc.stdin.write(json.dumps(msg) + "\n")
                self.proc.stdin.flush()
            except (BrokenPipeError, OSError):
                pass
        self.pending = None
        if not abort:
            self.big("Please wait...", "")

    def stop(self):
        if not (self.proc and self.proc.poll() is None):
            return
        if self.pending is not None:                                  # waiting at a prompt: a clean stop
            self.stopping = True
            self.reply(abort=True)
            return
        if messagebox.askyesno("Stop now?", "A trial is running. Better: press Circle on the pad (or close the PyBullet window) "
                               "to end the trial, then stop here.\n\nStop immediately? The trial in progress is lost."):
            self.stopping = True
            self.proc.terminate()
            if self.operator in ("dualsense", "gamepad"):
                self.quiet_pad()

    def quiet_pad(self):
        """After a forced stop the pad may still be rumbling: switch its outputs off from a fresh process."""
        head = f"import sys; sys.path.insert(0, r'{BTELEOP / 'src'}'); from bteleop.config import HapticConfig; "
        if self.operator == "gamepad":
            code = head + "from bteleop.devices.gamepad import XInput; xi = XInput(); [xi.rumble(i, 0, 0) for i in range(4)]"
        else:
            code = head + "from bteleop.devices.dualsense import DualSense; DualSense(HapticConfig(), wait_s=3).close()"
        threading.Thread(target=lambda: subprocess.run([sys.executable, "-c", code], capture_output=True, timeout=20,
                                                       creationflags=NO_WINDOW), daemon=True).start()

    def finished(self):
        rc = self.proc.wait()
        self.pending = None
        self.front()
        self.stop_btn.configure(state="disabled")
        self.status_var.set("")
        if self.stopping:
            self.outcome = "stopped"
            self.big("Session stopped", "What was already rated is saved. Start the same participant again to continue.", done=True)
        elif rc == 0:
            self.outcome = "ok"
            if self.mode == "practice":
                summary = [x.removeprefix("[practice] ") for x in self.log_lines if x.startswith("[practice]")]
                self.big("Practice finished", "\n".join(summary), done=True)
            elif self.mode == "test":
                self.big("Test run finished", "The whole flow ran without errors. (See the log below.)", done=True)
            else:
                self.big("Thank you!", f"The session is finished and saved in:\n{self.root_for(self.operator)}", done=True)
        else:
            self.outcome = "error"
            self.toggle_log(True)
            tail = "\n".join(list(self.log_lines)[-10:])
            self.big("Something went wrong", "The session stopped with an error. Last lines of the log:\n\n" + tail, done=True, error=True)
        if self.selftest:
            self.root.after(300, self.root.destroy)

    # ------------------------------------------------------------------------------------------ prompts
    def clear_prompt(self):
        self.root.unbind("<Return>")
        for c in self.prompt.winfo_children():
            c.destroy()
        try:
            self.root.unbind_all("<MouseWheel>")
        except tk.TclError:
            pass
        self.current = None

    def big(self, title, text, done=False, error=False):
        self.clear_prompt()
        tk.Label(self.prompt, text=title, font=H1, fg=RED if error else DARK, bg=BG).pack(pady=(30, 8))
        tk.Label(self.prompt, text=text, font=FONT, bg=BG, wraplength=720, justify="center").pack(pady=6)
        if done:
            self.button(self.prompt, "Back to start", self.back, primary=True).pack(pady=20)

    def front(self):
        """Bring the launcher back (it is minimised while a trial runs, so that it does not cover the simulation)."""
        if self.root.state() == "iconic":
            self.root.deiconify()
        self.root.lift()
        self.root.attributes("-topmost", True)
        self.root.after(400, lambda: self.root.attributes("-topmost", False))

    def back(self):
        self.show("setup")
        self.refresh()

    def handle(self, msg):
        kind = msg["kind"]
        if kind == "status":
            self.status_var.set(msg["text"])
            if "in progress" in msg["text"]:
                hint = msg["text"].split("in progress.", 1)[-1].strip()      # e.g. "Circle ends the trial, Options restarts it."
                self.big("Trial in progress", "Use the controller and the simulation window.\n\n" + hint)
                self.root.iconify()
            return
        self.front()
        if kind != "form":
            self.status_var.set("")                       # the trial is over: drop the stale "in progress" line
        self.pending, self.prompts = msg["id"], self.prompts + 1
        {"info": self.show_info, "confirm": self.show_confirm, "form": self.show_form,
         "briefing": self.show_briefing, "result": self.show_result}[kind](msg)
        if self.shots:
            self.root.after(500, lambda: self.snap(f"{self.prompts:02d}_{kind}"))
        if self.selftest:
            self.root.after(900 if self.shots else 150, self.autopilot)

    def show_info(self, msg):
        self.clear_prompt()
        tk.Label(self.prompt, text=msg["title"], font=H1, fg=DARK, bg=BG, wraplength=760, justify="left").pack(anchor="w", pady=(8, 8))
        tk.Label(self.prompt, text=msg["text"], font=("Segoe UI", 12), bg=BG, wraplength=760, justify="left").pack(anchor="w", pady=4)
        if msg.get("mono"):
            tk.Label(self.prompt, text=msg["mono"], font=MONO, bg=LIGHT, justify="left", anchor="w", padx=12, pady=8).pack(anchor="w", pady=10)
        go = lambda *_: self.reply(True)                              # noqa: E731
        self.button(self.prompt, msg["button"], go, primary=True).pack(anchor="w", pady=18)
        self.root.bind("<Return>", go)
        self.current = dict(submit=go, fill=lambda: None)

    # ------------------------------------------------------------------------------------------ briefing and result cards
    def scroll_area(self, parent):
        """A vertically scrolling frame (mouse wheel works); returns the inner frame to put widgets in."""
        outer = tk.Frame(parent, bg=BG)
        outer.pack(fill="both", expand=True)
        canvas = tk.Canvas(outer, bg=BG, highlightthickness=0)
        sb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        inner = tk.Frame(canvas, bg=BG)
        win = canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.root.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(int(-e.delta / 120), "units"))
        return inner

    def load_image(self, name, width):
        path = PKG / "shared" / "figures" / f"surface_{name}.png"
        try:
            from PIL import Image, ImageTk
            im = Image.open(path)
            img = ImageTk.PhotoImage(im.resize((width, int(im.height * width / im.width)), Image.Resampling.LANCZOS))
        except Exception:
            try:
                img = tk.PhotoImage(file=str(path)).subsample(max(1, 900 // width))
            except tk.TclError:
                return None
        self.keep.append(img)                                          # Tk drops images that nothing refers to
        return img

    def build_briefing(self, parent, b):
        """What the participant reads before a study: the scene, the situation, the objective and the ways to fail."""
        tk.Label(parent, text=b["title"], font=H1, fg=DARK, bg=BG, anchor="w").pack(anchor="w", pady=(2, 0))
        tk.Label(parent, text="Read this before you start.", font=FONT, fg=GREY, bg=BG).pack(anchor="w", pady=(0, 8))
        cols = tk.Frame(parent, bg=BG)
        cols.pack(fill="x")
        left, right = tk.Frame(cols, bg=BG), tk.Frame(cols, bg=BG)
        left.pack(side="left", anchor="n", padx=(0, 14))
        right.pack(side="left", fill="both", expand=True, anchor="n")
        img = self.load_image(b["image"], 400)
        if img:
            tk.Label(left, image=img, bg=BG, bd=1, relief="solid").pack(anchor="w")
        tk.Label(left, text="What you will see: the green flag is START, the red flag is FINISH and the yellow line is your path.",
                 font=("Segoe UI", 10), fg=GREY, bg=BG, wraplength=400, justify="left").pack(anchor="w", pady=(4, 0))

        def card(title, body, bg, title_fg=DARK, bold=False):
            f = tk.Frame(right, bg=bg, padx=12, pady=8)
            f.pack(fill="x", pady=(0, 8))
            tk.Label(f, text=title, font=("Segoe UI", 9, "bold"), fg=title_fg, bg=bg, anchor="w").pack(fill="x")
            tk.Label(f, text=body, font=FONT_B if bold else FONT, bg=bg, wraplength=440, justify="left", anchor="w").pack(fill="x", pady=(2, 0))

        card("THE SITUATION", b["situation"], LIGHT)
        card("YOUR OBJECTIVE", b["objective"], "#D5EBDA", GREEN, bold=True)
        card("HOW", b["how"], LIGHT)
        card("YOU FAIL IF", "\n".join("✗  " + f for f in b["fails"]), "#F9E4E1", RED)
        tk.Label(parent, text="CONTROLS\n" + b["controls"], font=MONO, bg=LIGHT, justify="left", anchor="w", padx=12, pady=8).pack(
            fill="x", pady=(2, 0))

    def show_briefing(self, msg):
        self.clear_prompt()
        foot = tk.Frame(self.prompt, bg=BG)
        foot.pack(side="bottom", fill="x", pady=(8, 0))
        self.build_briefing(self.scroll_area(self.prompt), msg)
        go = lambda *_: self.reply(True)                              # noqa: E731
        self.button(foot, msg["button"], go, primary=True).pack(anchor="w")
        self.root.bind("<Return>", go)
        self.current = dict(submit=go, fill=lambda: None)

    def show_result(self, msg):
        self.clear_prompt()
        ok = msg["passed"]
        tint = "#DCEFE0" if ok else "#F9E4E1"
        foot = tk.Frame(self.prompt, bg=BG)
        foot.pack(side="bottom", fill="x", pady=(8, 0))
        banner = tk.Frame(self.prompt, bg=tint)
        banner.pack(fill="x", pady=(8, 10))
        title = msg["title"][0].upper() + msg["title"][1:]
        tk.Label(banner, text=("✓  " if ok else "✗  ") + title, font=("Segoe UI", 22, "bold"), fg=GREEN if ok else RED,
                 bg=tint).pack(anchor="w", padx=16, pady=12)
        for r in msg["rules"]:
            row = tk.Frame(self.prompt, bg=LIGHT if r["ok"] else "#F9E4E1", padx=12, pady=7)
            row.pack(fill="x", pady=2)
            tk.Label(row, text="✓" if r["ok"] else "✗", font=("Segoe UI", 14, "bold"), fg=GREEN if r["ok"] else RED,
                     bg=row["bg"], width=2).pack(side="left")
            tk.Label(row, text=r["text"], font=FONT if r["ok"] else FONT_B, fg="black" if r["ok"] else RED, bg=row["bg"],
                     wraplength=720, justify="left").pack(side="left", anchor="w")
        tk.Label(self.prompt, text=msg["time"] + ("   |   a practice trial: not scored" if msg["practice"] else ""), font=("Segoe UI", 10),
                 fg=GREY, bg=BG).pack(anchor="w", pady=(10, 0))
        go = lambda *_: self.reply(True)                              # noqa: E731
        self.button(foot, msg["button"], go, primary=True).pack(anchor="w")
        self.root.bind("<Return>", go)
        self.current = dict(submit=go, fill=lambda: None)

    def preview(self):
        """Open the briefing of the selected study in its own window, as the participant will see it."""
        _, st = self.study()
        if not st:
            return
        from study_common import briefing_payload
        top = tk.Toplevel(self.root)
        top.title("Briefing preview: " + st.title)
        top.configure(bg=BG)
        top.geometry(f"960x{min(820, self.root.winfo_screenheight() - 90)}+60+40")
        pad = tk.Frame(top, bg=BG)
        pad.pack(fill="both", expand=True, padx=18, pady=12)
        self.build_briefing(self.scroll_area(pad), briefing_payload(st, self.op_var.get()))

    def show_confirm(self, msg):
        self.clear_prompt()
        tk.Label(self.prompt, text="Consent", font=H1, fg=DARK, bg=BG).pack(anchor="w", pady=(8, 8))
        tk.Label(self.prompt, text=msg["text"], font=("Segoe UI", 12), bg=BG, wraplength=760, justify="left").pack(anchor="w", pady=4)
        row = tk.Frame(self.prompt, bg=BG)
        row.pack(anchor="w", pady=20)
        yes = lambda: self.reply(True)                                # noqa: E731
        self.button(row, "Yes, agreed", yes, primary=True).pack(side="left", padx=(0, 12))
        self.button(row, "No", lambda: self.reply(False)).pack(side="left")
        self.current = dict(submit=yes, fill=lambda: None)

    def show_form(self, msg):
        self.clear_prompt()
        tk.Label(self.prompt, text=msg["title"], font=("Segoe UI", 16, "bold"), fg=DARK, bg=BG).pack(anchor="w", pady=(0, 6))
        foot = tk.Frame(self.prompt, bg=BG)
        foot.pack(side="bottom", fill="x", pady=(8, 0))
        outer = tk.Frame(self.prompt, bg=BG)
        outer.pack(fill="both", expand=True)
        canvas = tk.Canvas(outer, bg=BG, highlightthickness=0)
        sb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        inner = tk.Frame(canvas, bg=BG)
        win = canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.root.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(int(-e.delta / 120), "units"))
        items, vars_ = msg["items"], {}
        submit = self.button(foot, "Submit", lambda: collect(), primary=True)
        submit.pack(side="left")
        left = tk.Label(foot, bg=BG, fg=GREY, font=("Segoe UI", 10))
        left.pack(side="left", padx=12)

        def remaining():
            return [it for it in items if it["kind"] != "text" and not vars_[it["key"]].get()]

        def update(*_):
            n = len(remaining())
            submit.configure(state="normal" if n == 0 else "disabled")
            left.configure(text="" if n == 0 else f"{n} question{'s' if n != 1 else ''} still to answer")

        def collect():
            if remaining():
                return
            self.reply({it["key"]: (vars_[it["key"]].get() if it["kind"] != "text" else vars_[it["key"]].get().strip()) for it in items})

        for it in items:
            card = tk.Frame(inner, bg=LIGHT, padx=12, pady=8)
            card.pack(fill="x", pady=3, padx=(0, 8))
            tk.Label(card, text=it["label"], font=FONT, bg=LIGHT, wraplength=690, justify="left").pack(anchor="w")
            if it["kind"] == "scale":
                v = tk.IntVar(value=0)
                row = tk.Frame(card, bg=LIGHT)
                row.pack(anchor="w", pady=(6, 0))
                for n in range(it["lo"], it["hi"] + 1):
                    tk.Radiobutton(row, text=str(n), variable=v, value=n, indicatoron=0, width=5, font=FONT_B, bg="white", fg=DARK,
                                   selectcolor=MID, activebackground=MID, relief="solid", bd=1, pady=5).pack(side="left", padx=2)
            elif it["kind"] == "choice":
                v = tk.StringVar(value="")
                row = tk.Frame(card, bg=LIGHT)
                row.pack(anchor="w", pady=(6, 0))
                for c in it["choices"]:
                    tk.Radiobutton(row, text=c, variable=v, value=c, indicatoron=0, width=9, font=FONT_B, bg="white", fg=DARK,
                                   selectcolor=MID, activebackground=MID, relief="solid", bd=1, pady=5).pack(side="left", padx=2)
            else:
                v = tk.StringVar()
                tk.Entry(card, textvariable=v, font=FONT, width=70).pack(anchor="w", pady=(6, 0))
            vars_[it["key"]] = v
            v.trace_add("write", update)
        update()

        def fill():
            for k, it in enumerate(items):
                if it["kind"] == "scale":
                    vars_[it["key"]].set(min(it["hi"], it["lo"] + 2 + k % 3))
                elif it["kind"] == "choice":
                    vars_[it["key"]].set(it["choices"][0])
                else:
                    vars_[it["key"]].set("selftest")
        self.current = dict(submit=collect, fill=fill)

    # ------------------------------------------------------------------------------------------ helpers
    def autopilot(self):
        if self.current:
            self.current["fill"]()
            self.current["submit"]()

    def snap(self, name):
        try:
            self.root.update()
            Path(self.shots).mkdir(parents=True, exist_ok=True)
            grab_own_window(self.root).save(Path(self.shots) / f"{name}.png")       # only this window, never the screen
        except Exception as e:                                         # a screenshot is a dev aid, never fatal
            print("snapshot failed:", e)

    def check_pad(self):
        op = self.op_var.get()
        if op == "keyboard":
            messagebox.showinfo("Pad check", "The keyboard needs no check. Click inside the PyBullet window before using it.")
            return
        tool = BTELEOP / "tools" / ("check_gamepad.py" if op == "gamepad" else "test_dualsense.py")
        subprocess.Popen([sys.executable, str(tool)], cwd=str(tool.parent), creationflags=NEW_CONSOLE)
        if op == "gamepad":
            messagebox.showinfo("Pad check", "A console window opened. Follow its prompts (move the sticks, pull RT, press Start/B/Y; "
                                "B skips a step). Step 3 plays the vibration pattern whatever the checkbox says.")
        else:
            messagebox.showinfo("Pad check", "A console window opened. Follow its prompts (move the sticks, pull R2; Circle skips a step). "
                                "Step 5 plays the vibration pattern whatever the checkbox says.")

    def analyze(self):
        out = HERE / "analysis"
        r = subprocess.run([sys.executable, str(HERE / "analyze.py"), "--results", str(self.results), "--out", str(out)],
                           capture_output=True, text=True, creationflags=NO_WINDOW)
        if r.returncode:
            messagebox.showwarning("Analysis", (r.stdout + r.stderr).strip()[-600:] or "No results to analyze yet.")
        else:
            open_path(out)

    def close(self):
        if self.proc and self.proc.poll() is None:
            if not messagebox.askyesno("Quit", "A session is running. Stop it and quit?"):
                return
            self.stopping = True
            if self.pending is not None:
                self.reply(abort=True)
                try:
                    self.proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    self.proc.terminate()
            else:
                self.proc.terminate()
                if self.operator in ("dualsense", "gamepad"):
                    self.quiet_pad()
        self.root.destroy()

    def selftest_run(self):
        """A scripted operator, no windows: the launcher answers its own prompts and checks the saved files."""
        script, st = self.studies[2]
        self.study_var.set(st.title)
        self.pid_var.set("P91")
        if self.shots:
            self.refresh()
            self.snap("00_setup")
        for k in range(len(self.studies)):                                    # every briefing must build (the preview window)
            self.study_var.set(self.studies[k][1].title)
            self.preview()
            self.root.update()
            for w in self.root.winfo_children():
                if isinstance(w, tk.Toplevel):
                    w.destroy()
        self.study_var.set(st.title)
        cmd = [sys.executable, "-u", str(HERE / f"{script}.py"), "--participant", "P91", "--operator", "scripted", "--headless",
               "--trials", "1", "--no-practice", "--ui", "--out", str(self.results)]
        self.operator = "scripted"
        self.launch(cmd, "selftest", "selftest")
        self.root.after(300000, lambda: (setattr(self, "outcome", "timeout"), self.root.destroy()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", default=str(HERE / "results"), help="results root (default user-studies/results)")
    ap.add_argument("--selftest", action="store_true", help="drive the launcher automatically with a scripted operator and exit")
    ap.add_argument("--shots", default=None, help="with --selftest: save a screenshot of every prompt in this folder")
    a = ap.parse_args()
    results = tempfile.mkdtemp(prefix="study_ui_selftest_") if a.selftest else a.results
    root = tk.Tk()
    app = App(root, results, selftest=a.selftest, shots=a.shots)
    if a.selftest:
        root.after(200, app.selftest_run)
    root.mainloop()
    if a.selftest:
        d = Path(results) / "P91" / "s3"
        sess = json.loads((d / "session.json").read_text()) if (d / "session.json").exists() else {}
        rows = (d / "questionnaire.csv").read_text().strip().splitlines() if (d / "questionnaire.csv").exists() else []
        checks = {"session finished": app.outcome == "ok", "all conditions rated": len(rows) == 4, "final answers saved": "final" in sess,
                  "background saved": (Path(results) / "P91" / "participant.json").exists(), "prompts answered": app.prompts >= 8}
        for k, v in checks.items():
            print(("ok   " if v else "FAIL ") + k)
        print(f"results in {results}")
        sys.exit(0 if all(checks.values()) else 1)


if __name__ == "__main__":
    main()
