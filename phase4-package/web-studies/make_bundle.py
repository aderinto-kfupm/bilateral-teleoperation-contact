"""Packs what the browser loads: site/ = the static page + bundle/ (app.pack, the PyBullet wheel, pictures).
app.pack is a zip file under another name: download managers (IDM, ...) grab *.zip and leave the page with nothing.

    python make_bundle.py --data <pybullet_data folder> --out site [--rev <git revision>]       (the studies write it into session.json)
"""
import argparse
import shutil
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
MODELS = ["plane.urdf", "plane100.obj", "plane.mtl", "checker_blue.png", "table/table.urdf", "table/table.obj",
          "table/table.mtl", "table/table.png", "franka_panda"]            # everything the five scenes load


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--rev", help="code version to record (default: the REVISION file written by publish.sh)")
    a = ap.parse_args()
    shutil.copytree(HERE / "static", a.out, dirs_exist_ok=True)
    bundle = a.out / "bundle"
    bundle.mkdir(exist_ok=True)

    code = PKG / "src" / "bteleop" / "src" / "bteleop"
    studies = sorted((PKG / "user-studies").glob("study[1-4]_*.py")) + [PKG / "user-studies" / "study_common.py"]
    with zipfile.ZipFile(bundle / "app.pack", "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        z.write(HERE / "web_bridge.py", "web_bridge.py")
        stamp = HERE / "REVISION"
        z.writestr("REVISION", (a.rev or (stamp.read_text() if stamp.exists() else "unknown")).strip()[:12])
        for f in sorted(code.rglob("*.py")):
            z.write(f, f"src/bteleop/src/bteleop/{f.relative_to(code).as_posix()}")
        for f in studies:
            z.write(f, f"user-studies/{f.name}")
        for name in MODELS:
            src = a.data / name
            if not src.exists():
                raise SystemExit(f"[bundle] missing model {src}")
            for f in sorted(src.rglob("*")) if src.is_dir() else [src]:
                if f.is_file():
                    z.write(f, f"pybullet_data/{f.relative_to(a.data).as_posix()}")

    wheels = list((HERE / "wheel").glob("pybullet-*.whl"))
    if len(wheels) != 1:
        raise SystemExit("[bundle] expected exactly one PyBullet wheel in wheel/ (see wheel/Dockerfile)")
    shutil.copy(wheels[0], bundle / wheels[0].name)
    figures = PKG / "shared" / "figures"
    for f in [*figures.glob("surface_*.png"), figures / "kfupm_logo.png"]:
        shutil.copy(f, bundle / f.name)
    print(f"[bundle] {a.out}: " + ", ".join(f"{f.name} {f.stat().st_size // 1024} KB" for f in sorted(bundle.iterdir())))


if __name__ == "__main__":
    main()
