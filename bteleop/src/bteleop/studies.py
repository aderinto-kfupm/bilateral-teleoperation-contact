"""Simulation studies for the Phase 4/5 report (scripted and reactive operators, headless, deterministic).

  python -m bteleop.studies all          # everything (~15 min)
  python -m bteleop.studies surfaces     # every method on every surface
  python -m bteleop.studies gains        # admittance stiffness K_P and damping ratio
  python -m bteleop.studies press        # how fast R2 is pressed -> transient overshoot
  python -m bteleop.studies estimate     # joint-torque estimate vs ideal force; model error, torque noise, K_O
  python -m bteleop.studies curved       # force traces of C vs X (estimated / fixed / true normal) on curved surfaces
  python -m bteleop.studies guide        # X vs Xguide (path-guidance virtual fixture) for a wandering operator

Writes results/studies/<study>/ (runs.csv, figures) and results/studies/summary.md (all tables).
"""
import argparse
import csv
import os
import time
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .config import Config  # noqa: E402
from .devices.operators import Scripted  # noqa: E402
from .estimation.force_observer import MomentumObserver  # noqa: E402
from .experiment.metrics import metrics  # noqa: E402
from .experiment.scenarios import METHODS  # noqa: E402
from .experiment.trial import run_trial  # noqa: E402
from .sim.surfaces import SURFACES  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "results", "studies"))
SURF = list(SURFACES)
F_TH, F_FAIL = 10.0, 20.0
CURVED = ("cylinder", "dome", "sshape")


def trial(method="C", surface="plate", reactive=False, push=1.0, press_s=0.3, force="estimated", ctrl=None,
          observer=None, keep_rows=False, contact_thr=None, wander=0.0, seed=0):
    cfg = Config()
    cfg.sim.surface = surface
    if contact_thr is not None:
        cfg.obs.contact_thr = contact_thr
    if ctrl:
        cfg.ctrl = replace(cfg.ctrl, **ctrl)
    cfg.task.timeout_s = 15.0 + SURFACES[surface](0.0).length / 0.025
    dev = Scripted(cfg, push=push, reactive=reactive, press_s=press_s, wander=wander, seed=seed)
    rows, info = run_trial(cfg, method, dev, force_source=force, observer=observer, verbose=False)
    m = metrics(rows, cfg, info)
    m.update(method=method, operator=dev.name)
    return (m, rows) if keep_rows else m


def save(name, runs):
    d = os.path.join(ROOT, name)
    os.makedirs(d, exist_ok=True)
    keys = list(dict.fromkeys(k for r in runs for k in r))
    with open(os.path.join(d, "runs.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(runs)
    return d


def md_table(headers, rows):
    out = ["| " + " | ".join(headers) + " |", "|" + "---|" * len(headers)]
    out += ["| " + " | ".join(str(x) for x in r) + " |" for r in rows]
    return "\n".join(out)


CURRENT = {"study": None}


def note(title, text):
    d = os.path.join(ROOT, CURRENT["study"])
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "summary.md"), "a") as f:
        f.write(f"\n## {title}\n\n{text}\n")
    print(f"\n## {title}\n{text}")


def assemble():
    parts = []
    for n in STUDIES:
        f = os.path.join(ROOT, n, "summary.md")
        if os.path.exists(f):
            parts.append(open(f).read())
    with open(os.path.join(ROOT, "summary.md"), "w") as f:
        f.write("# Simulation studies\n" + "".join(parts))


# ---------------------------------------------------------------------------------------------------- studies
def study_surfaces():
    runs = []
    for surf in SURF:
        for meth in METHODS:
            for reactive in (False, True):
                m = trial(meth, surf, reactive=reactive)
                runs.append(m)
                print(f"  {surf:8s} {meth:8s} {m['operator']:8s} {'PASS' if m['success'] else 'FAIL'} "
                      f"peak {m['fn_peak']:7.2f} mean {m['fn_mean']:6.2f}")
    d = save("surfaces", runs)
    meths = list(METHODS)
    for op in ("scripted", "reactive"):
        P = np.array([[next(r["fn_peak"] for r in runs if r["surface"] == s and r["method"] == m and
                            r["operator"] == op) for m in meths] for s in SURF])
        ok = np.array([[next(r["success"] for r in runs if r["surface"] == s and r["method"] == m and
                             r["operator"] == op) for m in meths] for s in SURF])
        fig, ax = plt.subplots(figsize=(8, 3.6))
        im = ax.imshow(np.minimum(P, 60), cmap="RdYlGn_r", vmin=0, vmax=40, aspect="auto")
        for i in range(len(SURF)):
            for j in range(len(meths)):
                ax.text(j, i, f"{P[i, j]:.0f}{'' if ok[i, j] else '✗'}", ha="center", va="center", fontsize=8)
        ax.set_xticks(range(len(meths)), meths)
        ax.set_yticks(range(len(SURF)), SURF)
        ax.set_title(f"peak true normal force [N], {op} operator (✗ = trial failed)")
        fig.colorbar(im, label="N (clipped at 40)")
        fig.tight_layout()
        fig.savefig(os.path.join(d, f"peak_{op}.png"), dpi=130)
        plt.close(fig)
        rows = [[s] + [f"{P[i, j]:.1f}{'' if ok[i, j] else ' x'}" for j in range(len(meths))]
                for i, s in enumerate(SURF)]
        note(f"Surfaces x methods, {op} operator: peak true normal force [N] (x = fail)",
             md_table(["surface"] + meths, rows))


def study_gains():
    runs, traces = [], {}
    Md = Config().ctrl.Md
    for KP in (500, 1000, 1500, 3000, 6000):
        KD = 2 * np.sqrt(KP * Md)                                   # critically damped
        for meth in ("A", "C"):
            m, rows = trial(meth, "plate", ctrl=dict(KP=KP, KD=KD, Kh=KP), keep_rows=True)
            m.update(KP=KP, KD=round(KD, 1), zeta=1.0)
            runs.append(m)
            traces[(meth, "KP", KP)] = rows
    for zeta in (0.3, 0.5, 0.7, 1.0, 1.5):
        KP = 1500.0
        KD = 2 * zeta * np.sqrt(KP * Md)
        for meth in ("A", "C"):
            m, rows = trial(meth, "plate", ctrl=dict(KD=KD), keep_rows=True)
            m.update(KP=KP, KD=round(KD, 1), zeta=zeta)
            runs.append(m)
            traces[(meth, "zeta", zeta)] = rows
    d = save("gains", runs)
    Ke, depth = Config().ctrl.Ke, Config().haptic.push_depth
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    KPs = np.array([500, 1000, 1500, 3000, 6000])
    for meth, mk in (("A", "o-"), ("C", "s-")):
        sel = [r for r in runs if r["method"] == meth and r["zeta"] == 1.0]
        ax[0].plot([r["KP"] for r in sel], [r["fn_mean"] for r in sel], mk, label=f"{meth} mean")
        ax[0].plot([r["KP"] for r in sel], [r["fn_peak"] for r in sel], mk, alpha=0.4, label=f"{meth} peak")
    ax[0].plot(KPs, KPs * Ke / (KPs + Ke) * depth, "k:", label="K_eq x 20 mm (theory)")
    ax[0].axhline(F_TH, color="C3", ls=":", lw=0.8)
    ax[0].axhline(F_FAIL, color="r", lw=0.8)
    ax[0].set_xscale("log")
    ax[0].set_xlabel("admittance stiffness K_P [N/m] (critically damped)")
    ax[0].set_ylabel("true normal force [N]")
    ax[0].legend(fontsize=7)
    for zeta in (0.3, 0.7, 1.0, 1.5):
        rows = traces[("C", "zeta", zeta)]
        t = np.array([r["t"] for r in rows])
        ax[1].plot(t, [r["fn_true"] for r in rows], lw=1, label=f"C, zeta = {zeta}")
    ax[1].axhline(F_TH, color="C3", ls=":", lw=0.8)
    ax[1].set_xlim(0.5, 4)
    ax[1].set_xlabel("time [s]")
    ax[1].set_ylabel("true normal force [N]")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "gains.png"), dpi=130)
    plt.close(fig)
    rows = [[r["method"], r["KP"], r["KD"], r["zeta"], r["fn_peak"], r["fn_mean"], r["fn_std"],
             "pass" if r["success"] else "fail"] for r in runs]
    note("Gain study (plate, scripted operator, R2 fully pressed = 20 mm)",
         md_table(["method", "K_P", "K_D", "zeta", "peak [N]", "mean [N]", "std [N]", "result"], rows) +
         f"\n\nTheory for A: f = K_eq x depth, K_eq = K_P K_e/(K_P + K_e), K_e = {Ke:.0f} N/m.")


def study_press():
    runs = []
    for surf in ("plate", "wall"):
        for meth in ("A", "C"):
            for ps in (0.05, 0.1, 0.15, 0.2, 0.3, 0.5, 1.0):
                m = trial(meth, surf, press_s=ps)
                m.update(press_s=ps)
                runs.append(m)
    d = save("press", runs)
    fig, ax = plt.subplots(figsize=(6.5, 3.8))
    for surf, ls in (("plate", "-"), ("wall", "--")):
        for meth, mk in (("A", "o"), ("C", "s")):
            sel = [r for r in runs if r["surface"] == surf and r["method"] == meth]
            ax.plot([r["press_s"] for r in sel], [r["fn_peak"] for r in sel], mk + ls, label=f"{meth}, {surf}")
    ax.axhline(F_TH, color="C3", ls=":", lw=0.8, label="f_th")
    ax.axhline(F_FAIL, color="r", lw=0.8, label="failure")
    ax.set_xscale("log")
    ax.set_xlabel("R2 press time constant [s] (smaller = faster press)")
    ax.set_ylabel("peak true normal force [N]")
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "press.png"), dpi=130)
    plt.close(fig)
    rows = [[r["surface"], r["method"], r["press_s"], r["fn_peak"], r["fn_mean"], "pass" if r["success"] else "fail"]
            for r in runs]
    note("R2 press speed vs transient overshoot (scripted, R2 fully pressed)",
         md_table(["surface", "method", "press time constant [s]", "peak [N]", "mean [N]", "result"], rows))


def study_estimate():
    runs = []
    for surf in SURF:
        for meth in ("A", "C", "X"):
            for force in ("ideal", "estimated"):
                m = trial(meth, surf, force=force)
                m.update(study="source")
                runs.append(m)
    # wrong robot model: every link mass and inertia scaled (the tare removes only the error at the start pose)
    for scale in (0.9, 0.97, 0.99, 1.0, 1.01, 1.03, 1.1):
        for meth, surf in (("C", "plate"), ("X", "dome"), ("C", "wall")):
            obs = (lambda sc, s=scale: MomentumObserver(sc, sc.cfg.obs, mass_scale=s))
            m = trial(meth, surf, observer=obs)
            m.update(study="model", mass_scale=scale, noise=0.0, contact_thr=0.5)
            runs.append(m)
    # torque noise, with the default contact threshold (0.5 N) and one raised above the noise (1.5 N)
    for noise in (0.0, 0.1, 0.3):
        for thr in (0.5, 1.5):
            for meth, surf in (("C", "plate"), ("X", "dome"), ("C", "wall")):
                obs = (lambda sc, nz=noise: MomentumObserver(sc, sc.cfg.obs, noise=nz))
                m = trial(meth, surf, observer=obs, contact_thr=thr)
                m.update(study="noise", mass_scale=1.0, noise=noise, contact_thr=thr)
                runs.append(m)
    for k_o in (20, 60, 200):
        for noise in (0.0, 0.3):
            obs = (lambda sc, k=k_o, nz=noise: MomentumObserver(sc, sc.cfg.obs, noise=nz, k_o=k))
            m, rows = trial("C", "plate", observer=obs, keep_rows=True, contact_thr=1.5)
            m.update(study="gain", k_o=k_o, noise=noise)
            runs.append(m)
    d = save("estimate", runs)
    # figure: estimate vs truth for one run, plus robustness bars
    m, rows = trial("C", "wall", keep_rows=True)
    t = np.array([r["t"] for r in rows])
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    ax[0].plot(t, [r["fn_true"] for r in rows], "k", lw=1.2, label="true (PyBullet contact)")
    ax[0].plot(t, [r["fn_est"] for r in rows], "C1--", lw=1, label="estimated (joint torques)")
    ax[0].set_xlabel("time [s]")
    ax[0].set_ylabel("normal force [N]")
    ax[0].set_title("C on the wall (letters ACG)")
    ax[0].legend(fontsize=7)
    mod = [r for r in runs if r.get("study") == "model"]
    for meth, surf, mk in (("C", "plate", "o-"), ("X", "dome", "s-"), ("C", "wall", "^-")):
        sel = sorted([r for r in mod if r["method"] == meth and r["surface"] == surf], key=lambda r: r["mass_scale"])
        ax[1].plot([100 * (r["mass_scale"] - 1) for r in sel], [min(r["force_est_rms_err"], 30) for r in sel], mk,
                   label=f"{meth} on {surf}")
    ax[1].set_yscale("symlog", linthresh=1)
    ax[1].set_xlabel("model mass error [%]")
    ax[1].set_ylabel("force-estimate RMS error [N] (clipped at 30)")
    ax[1].set_title("wrong robot model (masses and inertias scaled)")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "estimate.png"), dpi=130)
    plt.close(fig)
    src = [r for r in runs if r.get("study") == "source"]
    rows = []
    for surf in SURF:
        for meth in ("A", "C", "X"):
            a = next(r for r in src if r["surface"] == surf and r["method"] == meth and r["force_source"] == "ideal")
            b = next(r for r in src if r["surface"] == surf and r["method"] == meth and r["force_source"] == "estimated")
            rows.append([surf, meth, a["fn_peak"], b["fn_peak"], a["fn_mean"], b["fn_mean"], b["force_est_rms_err"]])
    note("Controller on the ideal force vs on the joint-torque estimate (scripted)",
         md_table(["surface", "method", "peak ideal", "peak est.", "mean ideal", "mean est.", "est. RMS err [N]"], rows))
    note("Force-estimate robustness: wrong robot model (all link masses and inertias scaled)",
         md_table(["method", "surface", "mass error [%]", "est. RMS err [N]", "peak [N]", "mean [N]", "result"],
                  [[r["method"], r["surface"], round(100 * (r["mass_scale"] - 1)), r["force_est_rms_err"], r["fn_peak"],
                    r["fn_mean"], "pass" if r["success"] else "fail: " + r["fail_reason"]] for r in mod]))
    note("Force-estimate robustness: torque noise vs contact threshold",
         md_table(["method", "surface", "noise [Nm]", "contact thr. [N]", "est. RMS err [N]", "peak [N]", "mean [N]",
                   "result"],
                  [[r["method"], r["surface"], r["noise"], r["contact_thr"], r["force_est_rms_err"], r["fn_peak"],
                    r["fn_mean"], "pass" if r["success"] else "fail: " + r["fail_reason"]]
                   for r in runs if r.get("study") == "noise"]))
    note("Observer gain K_O vs torque noise (C on the plate, contact threshold 1.5 N)",
         md_table(["K_O [1/s]", "noise [Nm]", "est. RMS err [N]", "est. max err [N]", "peak [N]"],
                  [[r["k_o"], r["noise"], r["force_est_rms_err"], r["force_est_max_err"], r["fn_peak"]]
                   for r in runs if r.get("study") == "gain"]))


def study_curved():
    runs, traces = [], {}
    for surf in CURVED:
        for meth in ("C", "X", "Xfixed", "Xoracle"):
            m, rows = trial(meth, surf, keep_rows=True)
            runs.append(m)
            traces[(surf, meth)] = rows
    d = save("curved", runs)
    fig, ax = plt.subplots(1, len(CURVED), figsize=(5.2 * len(CURVED), 3.8), sharey=True)
    for i, surf in enumerate(CURVED):
        for meth in ("C", "X", "Xfixed", "Xoracle"):
            rows = traces[(surf, meth)]
            ax[i].plot([r["progress"] * 100 for r in rows], [r["fn_true"] for r in rows], lw=1, label=meth)
        ax[i].axhline(5, color="k", ls=":", lw=0.8, label="f_des = 5 N")
        ax[i].axhline(F_TH, color="C3", ls=":", lw=0.8, label="f_th")
        ax[i].set_xlabel("progress along the path [cm]")
        ax[i].set_title(surf)
    ax[0].set_ylabel("true normal force [N]")
    ax[0].set_ylim(0, 40)
    ax[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "curved.png"), dpi=130)
    plt.close(fig)
    note("Curved surfaces: paper method vs extension (scripted)",
         md_table(["surface", "method", "peak [N]", "mean [N]", "RMS err to 5 N", "normal err [deg]",
                   "path err [mm]", "result"],
                  [[r["surface"], r["method"], r["fn_peak"], r["fn_mean"], r["fn_rms_err_to_fdes"],
                    r["normal_err_mean_deg"], r["path_err_rms_mm"], "pass" if r["success"] else "fail"]
                   for r in runs]))


def study_guide():
    """Shared control: the guidance fixture (Xguide) against X for an operator whose stick drifts sideways."""
    surfs, wanders, seeds, meths = ("dome", "wall"), (0.0, 1.0, 2.0), (0, 1, 2), ("X", "Xguide")
    runs, traces = [], {}
    for surf in surfs:
        for w in wanders:
            for meth in meths:
                for sd in seeds:
                    m, rows = trial(meth, surf, wander=w, seed=sd, keep_rows=True)
                    m.update(wander=w, seed=sd)
                    runs.append(m)
                    if sd == 0 and w == 2.0:
                        traces[(surf, meth)] = rows
                    print(f"  {surf:5s} wander {w:.1f} {meth:6s} seed {sd} {'PASS' if m['success'] else 'FAIL'} "
                          f"path err rms {m['path_err_rms_mm']:5.1f} max {m['path_err_max_mm']:5.1f} mm "
                          f"peak {m['fn_peak']:5.2f} N")
    d = save("guide", runs)

    def sel(surf, w, meth, key):
        return [r[key] for r in runs if r["surface"] == surf and r["wander"] == w and r["method"] == meth]

    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6), sharey=True)
    for i, surf in enumerate(surfs):
        for j, meth in enumerate(meths):
            mu = [np.mean(sel(surf, w, meth, "path_err_rms_mm")) for w in wanders]
            sd = [np.std(sel(surf, w, meth, "path_err_rms_mm")) for w in wanders]
            ax[i].errorbar(np.array(wanders) + 0.03 * (2 * j - 1), mu, yerr=sd, marker="os"[j], capsize=3,
                           label=meth)
        ax[i].axhline(1e3 * Config().task.path_tol, color="C3", ls=":", lw=0.8, label="path tolerance")
        ax[i].set_xlabel("sideways stick drift [x tangential speed]")
        ax[i].set_title(surf)
    ax[0].set_ylabel("RMS path error in contact [mm]")
    ax[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "guide.png"), dpi=130)
    plt.close(fig)

    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    for i, surf in enumerate(surfs):
        S = _surface(surf)
        a, b = (S.e1, S.e2)
        P = S.path
        ax[i].plot(P @ a * 100, P @ b * 100, "k", lw=2.5, alpha=0.25, label="path")
        for meth in meths:
            rows = traces[(surf, meth)]
            T = np.array([[r["tip_x"], r["tip_y"], r["tip_z"]] for r in rows if r["contact_true"]])
            if len(T):
                ax[i].plot(T @ a * 100, T @ b * 100, lw=0.9, label=meth)
        ax[i].set_aspect("equal")
        ax[i].set_xlabel("stick axis 1 [cm]")
        ax[i].set_ylabel("stick axis 2 [cm]")
        ax[i].set_title(f"{surf}, drift 2.0, seed 0 (probe centre in contact)")
    ax[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(d, "guide_paths.png"), dpi=130)
    plt.close(fig)

    rows = []
    for surf in surfs:
        for w in wanders:
            for meth in meths:
                ok = sel(surf, w, meth, "success")
                rows.append([surf, w, meth, f"{np.mean(sel(surf, w, meth, 'path_err_rms_mm')):.1f}",
                             f"{np.mean(sel(surf, w, meth, 'path_err_max_mm')):.1f}",
                             f"{np.max(sel(surf, w, meth, 'fn_peak')):.1f}",
                             f"{np.mean(sel(surf, w, meth, 'time_s')):.1f}", f"{sum(ok)}/{len(ok)}"])
    note("Path guidance (shared control): X vs Xguide, operator with sideways drift (3 seeds)",
         md_table(["surface", "drift", "method", "path err RMS [mm]", "path err max [mm]", "peak [N]",
                   "time [s]", "pass"], rows))


def _surface(name):
    """The surface as built in the scene (its height depends on the table model)."""
    from .sim.scene import Scene
    cfg = Config()
    cfg.sim.surface = name
    sc = Scene(cfg, gui=False)
    S = sc.surf
    sc.close()
    return S


STUDIES = {"surfaces": study_surfaces, "gains": study_gains, "press": study_press, "estimate": study_estimate,
           "curved": study_curved, "guide": study_guide}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("study", choices=list(STUDIES) + ["all"])
    a = ap.parse_args()
    names = list(STUDIES) if a.study == "all" else [a.study]
    for n in names:
        t0 = time.time()
        print(f"[studies] {n} ...")
        CURRENT["study"] = n
        f = os.path.join(ROOT, n, "summary.md")
        if os.path.exists(f):
            os.remove(f)
        STUDIES[n]()
        print(f"[studies] {n} done in {time.time() - t0:.0f} s")
    assemble()
    print("[studies] results in", ROOT, "(summary.md)")


if __name__ == "__main__":
    main()
