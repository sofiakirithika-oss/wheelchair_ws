#!/usr/bin/env python3
"""
analyze_run.py
==============
Offline analysis of a characterisation CSV produced by
characterization_commander.py. No ROS required - run it on any machine
with numpy / pandas / matplotlib.

    python3 analyze_run.py large_room_baseline.csv --outdir results/large_room_baseline

Produces, in --outdir:
    metrics_summary.csv        one row per test phase, all numbers
    metrics_summary.md         same table, drop straight into the report
    velocity_tracking.png      commanded vs odom vs ground-truth velocity
    turning_circles.png        ground-truth XY paths for the circle phases

METRIC DEFINITIONS
------------------
Linear / angular step phases (lin_*, ang_*, spin_*):
    ss_actual     mean of the true (ground-truth) rate over the last 40 %
                  of the phase - the settled value
    ss_error      target - ss_actual
    ss_error_pct  100 * ss_error / target
    rise_time_s   time from 10 % to 90 % of target (ground truth)
    overshoot_pct 100 * (peak - target) / target   (0 if none)
    settle_time_s time to enter and stay within +/-5 % of ss_actual

Turning-circle phases (circle_*):
    nominal_r     v_cmd / w_cmd
    kinematic_r   mean(|gt_vx| / |gt_wz|) once settled
    geometric_r   radius of the circle least-squares-fitted to the gt path
    (compare the three: divergence exposes wheel-slip / plugin limits)

Odometry vs ground truth (whole run):
    odom_pos_rmse final-segment RMS of ||odom_xy - gt_xy||
    (meaningful ONLY if odometrySource=encoder; ~0 if it is 'world')
"""

import argparse
import os
import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def rise_time(t, y, target):
    """10%->90% of target. Returns nan if it never gets there."""
    if target == 0:
        return np.nan
    lo, hi = 0.1 * target, 0.9 * target
    s = np.sign(target)
    t_lo = t_hi = None
    for ti, yi in zip(t, y):
        if t_lo is None and s * yi >= s * lo:
            t_lo = ti
        if t_hi is None and s * yi >= s * hi:
            t_hi = ti
            break
    if t_lo is None or t_hi is None:
        return np.nan
    return t_hi - t_lo


def settle_time(t, y, ss, tol_frac=0.05):
    """Time from phase start until y stays within +/-tol of ss forever after."""
    if not np.isfinite(ss) or ss == 0:
        return np.nan
    band = abs(ss) * tol_frac
    t0 = t[0]
    last_out = t0
    for ti, yi in zip(t, y):
        if abs(yi - ss) > band:
            last_out = ti
    return last_out - t0


def overshoot_pct(y, target):
    if target == 0:
        return np.nan
    s = np.sign(target)
    peak = np.max(s * np.asarray(y)) * s
    ov = (peak - target) / target * 100.0
    return max(0.0, ov)


def fit_circle(x, y):
    """Least-squares circle fit (Kasa). Returns (cx, cy, r)."""
    x = np.asarray(x); y = np.asarray(y)
    A = np.c_[2 * x, 2 * y, np.ones(len(x))]
    b = x**2 + y**2
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy, c = sol
    r = np.sqrt(c + cx**2 + cy**2)
    return cx, cy, r


def analyze(csv_path, outdir):
    os.makedirs(outdir, exist_ok=True)
    df = pd.read_csv(csv_path)
    df["t"] = df["t"] - df["t"].iloc[0]

    rows = []
    circle_phases = []

    for phase, g in df.groupby("phase", sort=False):
        if phase == "settle" or phase == "init":
            continue
        g = g.sort_values("t")
        t = g["t"].to_numpy()
        t_rel = t - t[0]
        n = len(g)
        tail = g.iloc[int(0.6 * n):]  # last 40 %

        rec = {"phase": phase, "n_samples": n, "duration_s": round(t[-1] - t[0], 2)}

        if phase.startswith("lin_"):
            target = g["cmd_vx"].iloc[-1]
            y = g["gt_vx"].to_numpy()
            ss = tail["gt_vx"].mean()
            rec.update(dict(
                type="linear", target=target,
                ss_actual=round(ss, 4),
                ss_error=round(target - ss, 4),
                ss_error_pct=round(100 * (target - ss) / target, 2) if target else np.nan,
                rise_time_s=round(rise_time(t_rel, y, target), 3),
                overshoot_pct=round(overshoot_pct(y, target), 2),
                settle_time_s=round(settle_time(t_rel, y, ss), 3),
            ))

        elif phase.startswith("ang_") or phase.startswith("spin_"):
            target = g["cmd_wz"].iloc[-1]
            y = g["gt_wz"].to_numpy()
            ss = tail["gt_wz"].mean()
            rec.update(dict(
                type="angular", target=target,
                ss_actual=round(ss, 4),
                ss_error=round(target - ss, 4),
                ss_error_pct=round(100 * (target - ss) / target, 2) if target else np.nan,
                rise_time_s=round(rise_time(t_rel, y, target), 3),
                overshoot_pct=round(overshoot_pct(y, target), 2),
                settle_time_s=round(settle_time(t_rel, y, ss), 3),
            ))

        elif phase.startswith("circle_"):
            v_ss = tail["gt_vx"].mean()
            w_ss = tail["gt_wz"].mean()
            nominal_r = g["cmd_vx"].iloc[-1] / g["cmd_wz"].iloc[-1]
            kin_r = abs(v_ss / w_ss) if w_ss != 0 else np.nan
            # geometric fit on the settled portion of the path
            gx = tail["gt_x"].to_numpy(); gy = tail["gt_y"].to_numpy()
            try:
                _, _, geo_r = fit_circle(gx, gy)
            except Exception:
                geo_r = np.nan
            rec.update(dict(
                nominal_r=round(nominal_r, 3),
                kinematic_r=round(kin_r, 3),
                geometric_r=round(float(geo_r), 3),
                r_error_pct=round(100 * (geo_r - nominal_r) / nominal_r, 2),
            ))
            circle_phases.append((phase, g))

        rows.append(rec)
    summary = pd.DataFrame(rows)

    # ---- odometry vs ground truth (whole run, moving segments) ----
    moving = df[(df["cmd_vx"].abs() > 1e-3) | (df["cmd_wz"].abs() > 1e-3)]
    if len(moving) and moving["odom_x"].notna().any() and moving["gt_x"].notna().any():
        err = np.sqrt((moving["odom_x"] - moving["gt_x"])**2 +
                      (moving["odom_y"] - moving["gt_y"])**2)
        odom_rmse = float(np.sqrt(np.nanmean(err**2)))
    else:
        odom_rmse = np.nan

    # ---- write tables ----
    summary.to_csv(os.path.join(outdir, "metrics_summary.csv"), index=False)
    with open(os.path.join(outdir, "metrics_summary.md"), "w") as f:
        f.write(f"# Characterisation metrics: {os.path.basename(csv_path)}\n\n")
        f.write(summary.to_markdown(index=False))
        f.write(f"\n\nWhole-run odometry-vs-ground-truth position RMSE: "
                f"{odom_rmse:.4f} m\n")
        f.write("(Near zero means the diff-drive plugin is using "
                "odometrySource=world. Switch to 'encoder' to study real "
                "wheel-odometry drift.)\n")

    # ---- plot 1: velocity tracking ----
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    t = df["t"].to_numpy()
    ax1.plot(t, df["cmd_vx"].to_numpy(), label="commanded", lw=1.2)
    ax1.plot(t, df["gt_vx"].to_numpy(), label="ground truth", lw=1.0)
    if df["odom_vx"].notna().any():
        ax1.plot(t, df["odom_vx"].to_numpy(), label="odom", lw=0.8, alpha=0.7)
    ax1.set_ylabel("linear vx (m/s)"); ax1.legend(loc="upper right"); ax1.grid(alpha=0.3)
    ax2.plot(t, df["cmd_wz"].to_numpy(), label="commanded", lw=1.2)
    ax2.plot(t, df["gt_wz"].to_numpy(), label="ground truth", lw=1.0)
    if df["odom_wz"].notna().any():
        ax2.plot(t, df["odom_wz"].to_numpy(), label="odom", lw=0.8, alpha=0.7)
    ax2.set_ylabel("angular wz (rad/s)"); ax2.set_xlabel("time (s)")
    ax2.legend(loc="upper right"); ax2.grid(alpha=0.3)
    fig.suptitle(f"Velocity tracking - {df['tag'].iloc[0]}")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "velocity_tracking.png"), dpi=130)
    plt.close(fig)

    # ---- plot 2: turning circles ----
    if circle_phases:
        fig, ax = plt.subplots(figsize=(7, 7))
        for phase, g in circle_phases:
            ax.plot(g["gt_x"].to_numpy(), g["gt_y"].to_numpy(), lw=1.0, label=phase.replace("circle_", ""))
        ax.set_aspect("equal", "box")
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        ax.set_title("Ground-truth turning-circle paths")
        ax.legend(fontsize=7); ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(outdir, "turning_circles.png"), dpi=130)
        plt.close(fig)

    print(summary.to_string(index=False))
    print(f"\nodom-vs-ground-truth position RMSE (moving): {odom_rmse:.4f} m")
    print(f"\nWrote outputs to {outdir}/")
    return summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--outdir", default="results")
    args = ap.parse_args()
    analyze(args.csv, args.outdir)
