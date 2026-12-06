"""Aggregate the user-study results into tables and figures for the paper and report.

    python analyze.py                              # reads results/, writes analysis/
    python analyze.py --results D:/data --out D:/out

Reads  results/<participant>/<study>/trials.csv and questionnaire.csv  (written by study_common.py).
Writes analysis/<study>_conditions.csv  one row per condition: pass rate, peak force, time, path error, ratings
       analysis/<study>_conditions.tex  the same as a LaTeX table (booktabs)
       analysis/<study>_tests.csv       Wilcoxon signed-rank tests between conditions (needs scipy)
       analysis/<study>.png             peak force, path error and workload per condition
The unit of analysis is the participant: trials are averaged within a participant first, so the n in the tests is
the number of participants (a handful of participants can only show large effects; the tables say n).
"""
import argparse
import csv
import itertools
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
ORDER = ["baseline", "A", "B", "C", "X", "Xguide"]
GREEN, DARK, GREY = "#337F41", "#1F5130", "#9AA59C"
TITLES = {"s1": "Study 1: flat panel", "s2": "Study 2: curved part", "s3": "Study 3: dome", "s4": "Study 4: wall (ACG)"}
LIKERT = ["force_aware", "confidence", "trigger_control", "vib_changes", "cue_helpful"]


def read_rows(path):
    if not path.exists():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return np.nan


def tlx(row):
    """Raw-TLX style workload on 1-7 (higher = worse): mean of mental, effort, frustration and 8 - performance."""
    v = [num(row[k]) for k in ("mental", "effort", "frustration")] + [8 - num(row["performance"])]
    return float(np.mean(v))


def per_participant(trials, quest):
    """{condition: {participant: {metric: value}}} with trials averaged inside each participant."""
    out = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))
    for r in trials:
        d = out[r["condition"]][r["participant"]]
        d["pass"].append(r["success"] == "True")
        for k, col in (("peak", "fn_peak"), ("time", "time_s"), ("path", "path_err_rms_mm"), ("cov", "coverage_pct"),
                       ("loss", "contact_loss_max_s")):
            d[k].append(num(r[col]))
    for r in quest:
        d = out[r["condition"]][r["participant"]]
        d["tlx"].append(tlx(r))
        for k in LIKERT:
            d[k].append(num(r[k]))
    return {c: {p: {k: float(np.nanmean(v)) if len(v) and not np.all(np.isnan(v)) else np.nan for k, v in m.items()}
                for p, m in ps.items()} for c, ps in out.items()}


def ms(vals):
    v = np.array([x for x in vals if not np.isnan(x)])
    return (v.mean(), v.std(ddof=1) if len(v) > 1 else 0.0, len(v)) if len(v) else (np.nan, np.nan, 0)


def analyse(study, trials, quest, out):
    data = per_participant(trials, quest)
    conds = [c for c in ORDER if c in data]
    cols = [("pass", "pass rate [%]", 100), ("peak", "peak force [N]", 1), ("time", "time [s]", 1),
            ("path", "path error RMS [mm]", 1), ("cov", "coverage [%]", 1), ("loss", "max contact loss [s]", 1),
            ("tlx", "workload (1-7)", 1)] + [(k, k.replace("_", " ") + " (1-7)", 1) for k in LIKERT]
    table = []
    for c in conds:
        row = {"condition": c, "n participants": len(data[c])}
        for key, name, scale in cols:
            m, s, _ = ms([scale * d.get(key, np.nan) for d in data[c].values()])
            row[name] = "" if np.isnan(m) else f"{m:.1f} +- {s:.1f}"
        table.append(row)
    with open(out / f"{study}_conditions.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    short = [c for c in cols if c[0] in ("pass", "peak", "time", "path", "tlx")]
    with open(out / f"{study}_conditions.tex", "w") as f:
        f.write("\\begin{tabular}{@{}l" + "r" * (len(short) + 1) + "@{}}\n\\toprule\n")
        f.write("Condition & $n$ & " + " & ".join(n.replace("%", "\\%") for _, n, _ in short) + " \\\\\n\\midrule\n")
        for r in table:
            f.write(" & ".join([r["condition"], str(r["n participants"])] + [r[n].replace("+-", "$\\pm$") for _, n, _ in short])
                    + " \\\\\n")
        f.write("\\bottomrule\n\\end{tabular}\n")
    try:
        from scipy.stats import wilcoxon
    except ImportError:
        wilcoxon = None
    with open(out / f"{study}_tests.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["metric", "condition 1", "condition 2", "n pairs", "mean difference (1-2)", "wilcoxon p"])
        for key in ("peak", "path", "time", "tlx"):
            for a, b in itertools.combinations(conds, 2):
                ps = sorted(set(data[a]) & set(data[b]))
                x = np.array([data[a][p].get(key, np.nan) for p in ps])
                y = np.array([data[b][p].get(key, np.nan) for p in ps])
                ok = ~(np.isnan(x) | np.isnan(y))
                if ok.sum() < 2:
                    continue
                p = ""
                if wilcoxon and ok.sum() >= 3 and np.any(x[ok] != y[ok]):
                    p = f"{wilcoxon(x[ok], y[ok]).pvalue:.3f}"
                w.writerow([key, a, b, int(ok.sum()), f"{(x[ok] - y[ok]).mean():.2f}", p])
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.4))
    for ax, (key, label) in zip(axes, (("peak", "peak normal force [N]"), ("path", "path error RMS [mm]"),
                                       ("tlx", "workload (1 low - 7 high)"))):
        vals = [[d.get(key, np.nan) for d in data[c].values()] for c in conds]
        ax.boxplot([[x for x in v if not np.isnan(x)] for v in vals], patch_artist=True,
                   boxprops=dict(facecolor="#E3EFE6", color=DARK), medianprops=dict(color=DARK), whiskerprops=dict(color=DARK),
                   capprops=dict(color=DARK), flierprops=dict(markeredgecolor=GREY))
        for i, v in enumerate(vals, 1):
            ax.plot(np.full(len(v), i) + np.linspace(-0.12, 0.12, max(len(v), 1))[:len(v)], v, "o", color=GREEN, ms=4, alpha=0.8)
        if key == "peak":
            ax.axhline(20, color="#C0392B", lw=1, ls="--")
        ax.set_xticks(range(1, len(conds) + 1), conds)
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=0.3)
    fig.suptitle(f"{TITLES.get(study, study)}  (each dot = one participant)", color=DARK)
    fig.tight_layout()
    fig.savefig(out / f"{study}.png", dpi=170)
    plt.close(fig)
    print(f"[analyze] {study}: {len(set(p for c in conds for p in data[c]))} participants, conditions {conds}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", default=str(HERE / "results"))
    ap.add_argument("--out", default=str(HERE / "analysis"))
    a = ap.parse_args()
    root, out = Path(a.results), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    found = False
    for study in sorted({p.name for p in root.glob("*/s*") if p.is_dir()}):
        trials, quest = [], []
        for d in sorted(root.glob(f"*/{study}")):
            trials += read_rows(d / "trials.csv")
            quest += read_rows(d / "questionnaire.csv")
        if trials:
            analyse(study, trials, quest, out)
            found = True
    if not found:
        raise SystemExit(f"[analyze] no trials.csv under {root}")


if __name__ == "__main__":
    main()
