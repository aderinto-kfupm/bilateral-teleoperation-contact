"""Success/failure and metrics of one trial, scored on the TRUE contact force and geometry."""
import numpy as np


def metrics(rows, cfg, info):
    task, dt = cfg.task, cfg.sim.dt
    col = {k: np.array([r[k] for r in rows], float) for k in rows[0] if k != "phase"}
    done = any(r["phase"] == "done" for r in rows)
    fn, contact, s = col["fn_true"], col["contact_true"].astype(bool), col["progress"]
    L = info["path_length"]

    # contact loss: longest gap after first contact
    first = int(np.argmax(contact)) if contact.any() else len(contact)
    lost = ~contact[first:]
    edges = np.diff(np.r_[0, lost.astype(int), 0])
    runs = (np.where(edges == -1)[0] - np.where(edges == 1)[0]) * dt
    max_loss = float(runs.max()) if len(runs) else 0.0
    bins = np.linspace(0, L, 21)                                   # 20 equal pieces of the path
    on = contact & (col["path_err"] <= task.path_tol)              # in contact AND on the path
    covered = len(np.unique(np.clip(np.digitize(s[on], bins), 1, 20))) if on.any() else 0

    reasons = []
    if not done:
        reasons.append("timeout")
    elif s.max() < L - 0.02:
        reasons.append("ended before path end")
    if not contact.any():
        reasons.append("no contact")
    elif covered < round(20 * task.coverage_min):
        reasons.append(f"coverage {5 * covered}%")
    if fn.max() > task.f_fail:
        reasons.append(f"peak force > {task.f_fail:.0f} N")
    if max_loss > task.loss_fail_s:
        reasons.append("contact lost > 1 s")
    if col["joint_margin"].min() < 0.02:
        reasons.append("joint limit")

    est_err = np.linalg.norm(np.stack([col[f"fe_est_{a}"] - col[f"fe_true_{a}"] for a in "xyz"]), axis=0)
    d = np.diff(col["a_vib"]) / dt
    r3 = lambda v: None if v is None else round(float(v), 3)  # noqa: E731
    in_c = contact if contact.any() else np.ones_like(contact)
    return dict(
        scenario=info["name"], surface=info.get("surface", ""), operator=info["operator"],
        force_source=info["force_source"], success=not reasons, fail_reason="; ".join(reasons),
        time_s=r3(col["t"][-1]), fn_peak=r3(fn.max()), fn_mean=r3(fn[in_c].mean()), fn_std=r3(fn[in_c].std()),
        fn_rms_err_to_fdes=r3(np.sqrt(np.mean((fn[in_c] - cfg.ctrl.f_des) ** 2))),
        t_above_fth_s=r3((fn > cfg.ctrl.f_th).sum() * dt),
        contact_loss_max_s=r3(max_loss), contact_loss_total_s=r3(lost.sum() * dt), coverage_pct=5 * covered,
        path_err_rms_mm=r3(1e3 * np.sqrt(np.mean(col["path_err"][in_c] ** 2))),
        path_err_max_mm=r3(1e3 * col["path_err"][in_c].max()),
        sat_pct=r3(100 * col["saturated"].mean()), cue_rate_rms=r3(np.sqrt(np.mean(d ** 2))) if len(d) else 0,
        force_est_rms_err=r3(np.sqrt(np.mean(est_err ** 2))), force_est_max_err=r3(est_err.max()),
        normal_err_mean_deg=r3(col["normal_err_deg"][contact].mean()) if contact.any() else None,
        ctrl_ms_mean=r3(col["ctrl_ms"].mean()), ctrl_ms_max=r3(col["ctrl_ms"].max()))
