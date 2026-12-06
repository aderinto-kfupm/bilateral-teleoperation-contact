"""Turn src/bteleop/docs/studies/summary.md (written by `python -m bteleop.studies all`) into LaTeX tables, and copy the
study figures, so that no number in the paper, report or slides is typed by hand.

    python tools/make_tables.py        # -> shared/tables/*.tex, shared/figures/study_*.png
"""
import re
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STUDIES = ROOT / "src" / "bteleop" / "docs" / "studies"
TABLES, FIGS = ROOT / "shared" / "tables", ROOT / "shared" / "figures"


def sections():
    """{heading: (header cells, rows of cells)} for every markdown table in summary.md."""
    out, name, rows = {}, None, []
    for line in (STUDIES / "summary.md").read_text(encoding="utf-8").splitlines() + ["## end"]:
        if line.startswith("## "):
            if name and rows:
                out[name] = ([c.strip() for c in rows[0]], [[c.strip() for c in r] for r in rows[2:]])
            name, rows = line[3:].strip(), []
        elif line.startswith("|"):
            rows.append(line.strip().strip("|").split("|"))
    return out


def find(secs, start):
    return next(v for k, v in secs.items() if k.startswith(start))


def tex(s):
    return s.replace("_", "\\_").replace("%", "\\%").replace("&", "\\&")


def write(name, header, rows, align=None, bold_fail=True):
    """A bare tabular. A trailing ' x' on a cell (bteleop's failure mark) becomes a bold cell with a cross."""
    align = align or "l" + "r" * (len(header) - 1)

    def cell(c):
        if re.fullmatch(r"-?\d+\.\d{3,}", c):                        # 12.2514 -> 12.3, 0.302 -> 0.30
            c = f"{float(c):.1f}" if abs(float(c)) >= 10 else f"{float(c):.2f}"
        if bold_fail and re.search(r"\sx$", c):
            return "\\textbf{" + tex(c[:-2]) + "}$^{\\times}$"
        return tex(c)
    lines = ["\\begin{tabular}{@{}" + align + "@{}}", "\\toprule", " & ".join(tex(h) for h in header) + " \\\\", "\\midrule"]
    lines += [" & ".join(cell(c) for c in r) + " \\\\" for r in rows]
    lines += ["\\bottomrule", "\\end{tabular}", ""]
    (TABLES / f"{name}.tex").write_text("\n".join(lines), encoding="utf-8")
    print("wrote", name)


def main():
    TABLES.mkdir(parents=True, exist_ok=True)
    s = sections()
    write("surfaces_scripted", *find(s, "Surfaces x methods, scripted"))
    write("surfaces_reactive", *find(s, "Surfaces x methods, reactive"))

    h, rows = find(s, "Gain study")                 # K_P sweep at zeta = 1 and zeta sweep at K_P = 1500, methods side by side
    kp = {}
    for m, kpv, kd, z, peak, mean, std, res in rows:
        kp.setdefault((float(kpv), float(z)), {})[m] = (peak, res, kd)
    sweep = [(k, v) for k, v in sorted(kp.items()) if k[1] == 1.0]
    write("gains_kp", ["K_P [N/m]", "A peak [N]", "A", "C peak [N]", "C"],
          [[f"{k[0]:.0f}", v["A"][0], v["A"][1], v["C"][0], v["C"][1]] for k, v in sweep], "rrlrl")
    damp = [(k, v) for k, v in sorted(kp.items(), key=lambda kv: kv[0][1]) if k[0] == 1500.0]
    write("gains_zeta", ["zeta", "K_D [N s/m]", "A peak [N]", "A", "C peak [N]", "C"],
          [[f"{k[1]:g}", v["C"][2], v["A"][0], v["A"][1], v["C"][0], v["C"][1]] for k, v in damp], "rrrlrl")

    h, rows = find(s, "R2 press speed")
    pv = {}
    for surf, m, tc, peak, mean, res in rows:
        if surf == "plate":
            pv.setdefault(tc, {})[m] = (peak, res)
    write("press", ["press time const. [s]", "A peak [N]", "A", "C peak [N]", "C"],
          [[tc, v["A"][0], v["A"][1], v["C"][0], v["C"][1]] for tc, v in pv.items()], "rrlrl")

    h, rows = find(s, "Force-estimate robustness: wrong robot model")
    write("estimate_mass", ["method", "surface", "mass error [%]", "RMS error [N]", "peak [N]", "result"],
          [[r[0], r[1], r[2], r[3], r[4], r[6]] for r in rows if r[2] in ("-10", "-3", "0", "3", "10")], "llrrrl")

    h, rows = find(s, "Force-estimate robustness: torque noise")
    write("estimate_noise", h, rows, "llrrrrrl")
    write("curved", *find(s, "Curved surfaces"), "llrrrrrl")
    write("guide", *find(s, "Path guidance"), "lrlrrrrr")
    for f in ("peak_scripted", "peak_reactive", "gains", "press", "estimate", "curved", "guide", "guide_paths"):
        shutil.copy(STUDIES / f"{f}.png", FIGS / f"study_{f}.png")
    print("copied figures")


if __name__ == "__main__":
    main()
