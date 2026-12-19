"""Closed-loop bench metrics, direction-normalised. Rebuild from trials.csv."""
import csv
from pathlib import Path
from collections import defaultdict

import matplotlib.pyplot as plt
import numpy as np

root = Path(__file__).parent
groups = defaultdict(list)
with (root / "trials.csv").open() as f:
    for row in csv.DictReader(f):
        groups[row["trial"]].append(row)
fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained", sharex=True)
with (root / "summary.csv").open("w", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow("trial target_rpm mean_final_500ms_rpm error_rpm first_90_ms peak_pwm_permille".split())
    for trial, rows in sorted(groups.items()):
        axis, ref, rep = trial.split("_")
        ref = int(ref)
        sign = 1 if axis[1] == "f" else -1
        t = np.array([int(r["time_us"]) for r in rows]) / 1e6
        t -= t[40]
        x = np.array([int(r["forward_count"]) for r in rows]) * sign
        pwm = np.array([int(r["applied_permille"]) for r in rows]) * sign
        other = "right_count" if axis[0] == "l" else "left_count"
        if (len(rows) != 440 or any(int(r[other]) for r in rows) or
                any(int(r["target_rpm"])*sign != (ref if 40 <= i < 240 else 0)
                    for i, r in enumerate(rows))):
            raise ValueError(trial)
        speed = (x[4:]-x[:-4]) * 60 / (1560 * (t[4:]-t[:-4]))
        hit = np.flatnonzero((t[4:] >= 0) & (t[4:] < 1) & (speed >= 0.9*ref))
        avg = (x[240]-x[140])*60 / (1560*(t[240]-t[140]))
        writer.writerow([trial, ref, round(avg,3), round(avg-ref,3),
                         round(t[hit[0]+4]*1000) if hit.size else "", pwm.max()])
        if rep != "1":
            continue
        ax = axes.flat[["lf","rf","lb","rb"].index(axis)]
        color = {12:"#367b91",25:"#15835e",40:"#cb5527"}[ref]
        ax.plot(t[4:],speed,color=color, lw=1, label=f"{ref} rpm")
        ax.hlines(ref,0,1,color="#363636",lw=1,ls="--")
        ax.axvline(1,color="#999999",lw=0.8)
        ax.set_xlim(-0.05,1.6)
        ax.set_ylim(-3,48)
        ax.grid(alpha=.16)
        ax.spines[["top","right"]].set_visible(False)
for ax, title in zip(axes.flat, ["Left forward","Right forward","Left reverse","Right reverse"]):
    ax.set_title(title, loc="left")
axes[0,0].legend(ncol=3, fontsize=8,loc="upper right")
fig.suptitle("Wheel speed PI   /   200 Hz   ·   12 V setting   ·   Unloaded")
fig.supxlabel("Time (s)   /   Zero drive at 1.0 s")
fig.supylabel("Speed in commanded direction (rpm)   /   trailing 20 ms")
fig.savefig(root/"response.png",dpi=150)
