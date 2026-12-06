"""Push-depth pilot on the v2 code (bteleop): is the task neither trivial nor impossible?

A scripted operator traces the plate path while pulling R2 so that its reference ends `depth` mm below the surface
(R2 fully pressed = 20 mm). Peak true normal force for the baseline, A and C; pass/fail per the task rules.
Takes about a minute.    python tools/pilot_sweep.py    -> shared/tables/pilot.tex, shared/figures/pilot.pdf
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "bteleop" / "src"))
from bteleop.config import Config  # noqa: E402
from bteleop.studies import trial  # noqa: E402

DEPTHS = [0, 1, 2, 3, 4, 5, 7.5, 10, 15, 20]            # mm past the surface
METHODS = ["baseline", "A", "C"]


def main():
    full = Config().haptic.push_depth * 1e3              # mm at R2 fully pressed
    res = {m: [trial(m, "plate", push=d / full) for d in DEPTHS] for m in METHODS}
    lines = ["\\begin{tabular}{@{}l" + "r" * len(DEPTHS) + "@{}}", "\\toprule",
             "Depth [mm] & " + " & ".join(f"{d:g}" for d in DEPTHS) + " \\\\", "\\midrule"]
    for m in METHODS:
        cells = [(f"\\textbf{{{r['fn_peak']:.1f}}}" if not r["success"] else f"{r['fn_peak']:.1f}") for r in res[m]]
        lines.append(m + " & " + " & ".join(cells) + " \\\\")
    lines += ["\\bottomrule", "\\end{tabular}", ""]
    (ROOT / "shared" / "tables" / "pilot.tex").write_text("\n".join(lines), encoding="utf-8")
    fig, ax = plt.subplots(figsize=(4.2, 2.6))
    for m, c in zip(METHODS, ["#B03A2E", "#C98A00", "#337F41"]):
        ax.plot(DEPTHS, [r["fn_peak"] for r in res[m]], "o-", color=c, ms=3.5, lw=1.4, label=m)
    ax.axhline(20, color="k", ls=":", lw=1)
    ax.text(0.2, 21, "20 N limit", fontsize=7)
    ax.set_xlabel("reference depth past the surface [mm]")
    ax.set_ylabel("peak normal force [N]")
    ax.set_ylim(0, 110)
    ax.legend(frameon=False, fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(ROOT / "shared" / "figures" / "pilot.pdf")
    for m in METHODS:
        print(m, [(d, round(r["fn_peak"], 1), "ok" if r["success"] else "FAIL") for d, r in zip(DEPTHS, res[m])])


if __name__ == "__main__":
    main()
