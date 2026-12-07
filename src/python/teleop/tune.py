#!/usr/bin/env python3
"""Gain sweep for the admittance (Md, KD, KP) and virtual-feedback (Kh, Dh) gains.

  python -m teleop.tune            # headless; writes results/<stamp>/tune.{csv,json} and figures/tune.pdf

Every combination is run on scenario C (the paper's method) with the scripted operator (stress test, H2)
and the reactive operator (H1), plus the curved scenario X (reactive). KD is set from a damping ratio,
KD = 2*zeta*sqrt(KP*Md), and Kh = KP so the virtual force equals the contact force in steady state.

Selection rule: all three runs succeed, peak force under the scripted operator <= 1.1*f_th (the bound
tests/test_controller.py asserts), no contact loss; then the lowest cue variation (cue_hf_rms, H1) wins,
ties broken by the force-tracking RMS error on the curved surface. f_th is a safety spec and is not swept.
"""
import csv
import itertools
import json
import os
import time
from dataclasses import asdict
from types import SimpleNamespace

import numpy as np

from . import config
from .controller import Params
from .run import metrics, run_scenario

# ponytail: full grid (81 combos x 3 runs, minutes). Random/Bayesian search if the grid grows.
GRID = dict(KP=(750.0, 1500.0, 3000.0), Md=(1.0, 2.0, 4.0), zeta=(0.7, 1.0, 1.5), Dh=(10.0, 25.0, 50.0))
RUNS = (("C", "scripted"), ("C", "reactive"), ("X", "reactive"))
PEAK_FACTOR = 1.1
GAINS = ("KP", "Md", "KD", "Kh", "Dh")
CONFIRM_SEEDS = range(10)


def evaluate(overrides, seed):
    out = []
    for scen, operator in RUNS:
        args = SimpleNamespace(gui=False, operator=operator, controller_index=0, clutch_button=None, seed=seed)
        rows, P = run_scenario(scen, args, overrides)
        out.append(metrics(scen, rows, P) if rows else dict(success=False))
    return out


def summarize(label, overrides, seed=config.SEED):
    Ps = Params(**overrides)
    ms, mr, mx = evaluate(overrides, seed)
    inf = lambda v: np.inf if v is None else v
    return dict(
        label=label, KP=Ps.KP, Md=Ps.Md, KD=round(Ps.KD, 2), Kh=Ps.Kh, Dh=Ps.Dh,
        zeta=round(Ps.KD / (2 * np.sqrt(Ps.KP * Ps.Md)), 3),
        ok=bool(ms["success"] and mr["success"] and mx["success"]),
        peak_scripted=inf(ms.get("fn_peak")), peak_reactive=inf(mr.get("fn_peak")),
        loss_max_s=max(inf(m.get("contact_loss_max_s")) for m in (ms, mr, mx)),
        cue_hf_rms=inf(mr.get("cue_hf_rms")), x_rms_err=inf(mx.get("fn_rms_err")))


def feasible(r, f_th):
    return r["ok"] and r["peak_scripted"] <= PEAK_FACTOR * f_th and r["loss_max_s"] == 0


def confirm(r):
    """Re-run one gain set over CONFIRM_SEEDS: mean and std of the selection metrics (the sweep is one seed)."""
    runs = [summarize("seed", {k: r[k] for k in GAINS}, s) for s in CONFIRM_SEEDS]
    stat = {k: (float(np.mean([x[k] for x in runs])), float(np.std([x[k] for x in runs])))
            for k in ("peak_scripted", "cue_hf_rms", "x_rms_err")}
    return dict(stat, n_ok=sum(x["ok"] for x in runs), n=len(runs))


def figure(rows, best, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(5, 3.6))
    ok = [r for r in rows if r["label"] == "grid" and np.isfinite(r["cue_hf_rms"])]
    sc = ax.scatter([r["cue_hf_rms"] for r in ok], [r["peak_scripted"] for r in ok],
                    c=[r["zeta"] for r in ok], cmap="viridis", s=18)
    fig.colorbar(sc, label=r"damping ratio $\zeta$")
    for r, mk, lab in ((rows[0], "s", "default"), (best, "*", "selected")):
        if r:
            ax.scatter(r["cue_hf_rms"], r["peak_scripted"], marker=mk, s=110, facecolors="none",
                       edgecolors="r", linewidths=1.5, label=lab)
    ax.axhline(PEAK_FACTOR * Params().f_th, color="k", ls=":", lw=0.8)
    ax.set_xlabel("cue variation (reactive operator)"); ax.set_ylabel("peak force, scripted [N]")
    ax.legend(fontsize=7); fig.tight_layout(); fig.savefig(path); plt.close(fig)


def main():
    outdir = config.RESULTS / time.strftime("%Y%m%d_%H%M%S")
    os.makedirs(outdir, exist_ok=True)
    rows = [summarize("default", {})]
    combos = list(itertools.product(*GRID.values()))
    for i, (kp, md, z, dh) in enumerate(combos, 1):
        ov = dict(KP=kp, Md=md, KD=2 * z * np.sqrt(kp * md), Kh=kp, Dh=dh)
        rows.append(summarize("grid", ov))
        print(f"[{i}/{len(combos)}] KP={kp:.0f} Md={md} zeta={z} Dh={dh}  ok={rows[-1]['ok']} "
              f"peak={rows[-1]['peak_scripted']} cue={rows[-1]['cue_hf_rms']}", flush=True)
    f_th = Params().f_th
    cand = [r for r in rows[1:] if feasible(r, f_th)]
    best = min(cand, key=lambda r: (r["cue_hf_rms"], r["x_rms_err"])) if cand else None
    with open(outdir / "tune.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    conf = {name: confirm(r) for name, r in (("default", rows[0]), ("selected", best)) if r}
    meta = dict(seed=config.SEED, confirm_seeds=list(CONFIRM_SEEDS), grid=GRID, runs=RUNS, peak_factor=PEAK_FACTOR,
                defaults=asdict(Params()), default=rows[0], best=best, confirm=conf,
                n_feasible=len(cand), n_total=len(rows) - 1)
    with open(outdir / "tune.json", "w") as f:
        json.dump(meta, f, indent=1, default=float)
    config.FIGURES.mkdir(exist_ok=True)
    figure(rows, best, config.FIGURES / "tune.pdf")
    print(f"feasible {len(cand)}/{len(rows) - 1}; default={rows[0]}\nbest={best}\nconfirm={conf}\nsaved to {outdir}")


if __name__ == "__main__":
    main()
