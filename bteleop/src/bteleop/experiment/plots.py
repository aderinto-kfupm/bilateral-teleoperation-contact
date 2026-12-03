"""Per-trial dashboard and multi-trial comparison plots."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def dashboard(rows, cfg, title, path):
    c = {k: np.array([r[k] for r in rows], float) for k in rows[0] if k != "phase"}
    t = c["t"]
    fig, ax = plt.subplots(4, 1, figsize=(9, 10), sharex=True)
    ax[0].plot(t, c["fn_true"], "k", lw=1.2, label="f_n true (PyBullet contact)")
    ax[0].plot(t, c["fn_est"], "C1--", lw=1, label="f_n estimated (joint torques)")
    ax[0].plot(t, c["f_hn"], "C2", lw=0.8, alpha=0.8, label="f_h,n virtual feedback")
    ax[0].axhline(cfg.ctrl.f_th, color="C3", ls=":", label="f_th")
    ax[0].axhline(cfg.task.f_fail, color="r", lw=0.8, label="failure 20 N")
    ax[0].fill_between(t, 0, c["saturated"] * cfg.task.f_fail, color="C3", alpha=0.08, label="saturation latched")
    ax[0].set_ylabel("force [N]")
    ax[0].set_title(title)
    ax[0].legend(fontsize=7, ncol=3)
    ax[1].plot(t, c["a_vib"], label="a_vib (rumble)")
    ax[1].plot(t, c["a_trig"], label="a_trig (R2 resistance)")
    ax[1].plot(t, c["push"], "k:", lw=0.8, label="R2 travel (push)")
    ax[1].set_ylabel("0..1")
    ax[1].legend(fontsize=7, ncol=3)
    ax[2].plot(t, 1e3 * c["d_ref"], label="p_h (operator)")
    ax[2].plot(t, 1e3 * c["d_sat"], label="p_d (after saturation)")
    ax[2].plot(t, 1e3 * c["d_cmd"], label="p_c (robot command)")
    ax[2].plot(t, 1e3 * c["gap"], "k", lw=0.8, label="probe (measured)")
    ax[2].axhline(0, color="k", lw=0.5)
    ax[2].set_ylabel("distance from surface\nalong the normal [mm]")
    ax[2].legend(fontsize=7, ncol=4)
    ax[3].plot(t, 100 * c["progress"], label="progress along the path [cm]")
    ax[3].plot(t, 1e3 * c["path_err"], label="distance from the path [mm]")
    ax[3].legend(fontsize=7)
    ax[3].set_xlabel("time [s]")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def comparison(results, cfg, path):
    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for name, rows in results:
        t = [r["t"] for r in rows]
        ax[0].plot(t, [r["fn_true"] for r in rows], lw=1, label=name)
        ax[1].plot(t, [r["fb"] for r in rows], lw=1, label=name)
    ax[0].axhline(cfg.ctrl.f_th, color="C3", ls=":", lw=0.8)
    ax[0].axhline(cfg.task.f_fail, color="r", lw=0.8)
    ax[0].set_ylabel("true normal force [N]")
    ax[0].set_yscale("symlog", linthresh=20)
    ax[1].set_ylabel("feedback force [N]")
    ax[1].set_xlabel("time [s]")
    ax[0].legend(fontsize=8, ncol=4)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
