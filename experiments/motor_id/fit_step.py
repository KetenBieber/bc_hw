"""Fit one rest-to-constant PWM step using signed wheel counts. No device I/O."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares


def fit_step(rows, counts_per_turn=1560):
    wheel = rows[0]["wheel"] if rows else None
    if wheel not in ("left", "right") or any(r["wheel"] != wheel for r in rows):
        raise ValueError("one wheel per record")
    if counts_per_turn <= 0:
        raise ValueError("invalid counts_per_turn")
    t = np.array([int(r["time_us"]) for r in rows], dtype=np.int64)
    duty = np.array([int(r["applied_permille"]) for r in rows])
    counts = np.array([int(r["forward_count"]) for r in rows], dtype=np.int64)
    vm = np.array([float(r["vm_v"]) for r in rows])
    if not np.all(np.isfinite(vm) & (vm > 0)) or np.ptp(vm) > 0.05 * np.mean(vm):
        raise ValueError("check VM voltage or supply sag")
    on = np.flatnonzero(duty)
    if not len(on) or abs(int(duty[on[0]])) > 1000:
        raise ValueError("invalid applied duty")
    start, stop = on[0], on[-1] + 1
    u = int(duty[start])
    if not np.all(duty[start:stop] == u):
        raise ValueError("expected a single uninterrupted step")
    if start < 5 or stop - start < 30 or stop == len(rows):
        raise ValueError("need baseline, step and recorded stop")
    if np.ptp(counts[:start + 1]) > 1:
        raise ValueError("wheel moving before step")
    dt = np.diff(t[:stop + 1]) * 1e-6
    if np.any(dt <= 0) or np.max(dt) > 0.025:
        raise ValueError("bad timestamps or missing data")
    # Each row latches position just before applying that row's command.
    x = (t[start:stop + 1] - t[start]) * 1e-6
    y = np.sign(u) * (counts[start:stop + 1] - counts[start])
    if y[-1] < 30 or np.min(y) < -2:
        raise ValueError("insufficient movement or wrong polarity")
    speed = y[-1] / x[-1]

    def residual(params):
        gain, tau, delay = params
        z = np.maximum(x - delay, 0.0)
        return gain * (z + tau * np.expm1(-z / tau)) - y

    fit = least_squares(residual, [speed, x[-1] / 8, x[-1] / 50],
                        bounds=([0, 1e-6, 0], [np.inf, x[-1], x[-1] / 2]),
                        loss="soft_l1", x_scale="jac")
    rate, tau, delay = fit.x
    rms = np.sqrt(np.mean(fit.fun ** 2))
    if not fit.success or delay + 5 * tau > x[-1] or tau < 2 * np.median(dt):
        raise ValueError("unresolved dynamics: sample faster or extend step")
    if rms > max(1.0, 0.01 * y[-1]):
        raise ValueError("poor model fit")
    return dict(wheel=wheel, applied_permille=u, vm_v=float(np.mean(vm[start:stop])),
                steady_rpm=float(np.sign(u) * rate * 60 / counts_per_turn),
                tau_s=float(tau), delay_s=float(delay), rms_counts=float(rms))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--counts-per-turn", type=int, default=1560)
    args = parser.parse_args()
    with args.csv.open(encoding="utf-8-sig", newline="") as f:
        result = fit_step(list(csv.DictReader(f)), args.counts_per_turn)
    print(json.dumps(result, indent=2, allow_nan=False))
