"""Offscreen renders of the five inspection surfaces (probe at the start of the yellow path) for the paper,
report and slides. Uses PyBullet's software renderer, so no window or GPU is needed.

    python tools/render_surfaces.py            # -> shared/figures/surface_<name>.png and surfaces.png
"""
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pybullet as p

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "bteleop" / "src"))
from bteleop.config import Config  # noqa: E402
from bteleop.experiment.trial import Overlay  # noqa: E402
from bteleop.sim.scene import Scene  # noqa: E402
from bteleop.sim.surfaces import SURFACES  # noqa: E402

OUT = ROOT / "shared" / "figures"
LABEL = {"plate": "plate", "slope": "slope (20$^\\circ$)", "cylinder": "cylinder (R = 0.30 m)",
         "dome": "dome (R = 0.20 m)", "wall": "wall (letters ACG)"}


def render(name, w=900, h=640):
    cfg = Config()
    cfg.sim.surface = name
    sc = Scene(cfg, gui=False)
    S = sc.surf
    ov = Overlay.__new__(Overlay)                              # reuse its yellow path strip, nothing else
    ov.p, ov.S = p, S
    ov._path_strip(dict(physicsClientId=sc.cid))
    c0, n0 = S.closest(S.path[0])
    tip = c0 + n0 * (cfg.sim.probe_radius + 0.012)
    for _ in range(240):
        sc.command_tip(tip)
        sc.step()
    dist, yaw, pitch, tgt = S.overview
    view = p.computeViewMatrixFromYawPitchRoll(tgt, dist, yaw, pitch, 0, 2, physicsClientId=sc.cid)
    proj = p.computeProjectionMatrixFOV(45, w / h, 0.05, 5.0)
    img = p.getCameraImage(w, h, view, proj, renderer=p.ER_TINY_RENDERER, physicsClientId=sc.cid)[2]
    sc.close()
    return np.reshape(np.asarray(img, np.uint8), (h, w, 4))[:, :, :3]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    imgs = {}
    for name in SURFACES:
        imgs[name] = render(name)
        plt.imsave(OUT / f"surface_{name}.png", imgs[name])
        print("saved", OUT / f"surface_{name}.png")
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.6))
    for ax, name in zip(axes.ravel(), imgs):
        ax.imshow(imgs[name])
        ax.set_title(LABEL[name], fontsize=11)
        ax.axis("off")
    for ax in axes.ravel()[len(imgs):]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(OUT / "surfaces.png", dpi=150)


if __name__ == "__main__":
    main()
