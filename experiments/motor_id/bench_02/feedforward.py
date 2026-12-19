import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).parent
with (root / "summary.csv").open() as f:
    data = list(csv.DictReader(f))
with (root.parent / "bench_01/summary.csv").open() as f:
    prior = list(csv.DictReader(f))

fig, axes = plt.subplots(1, 2, figsize=(12, 5), layout="constrained")
with (root / "feedforward.csv").open("w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["axis", "min_rpm", "max_rpm", "permille_per_rpm", "offset_permille",
                "train_rmse_rpm", "previous_run_rmse_rpm"])
    for axis, name, color in zip(("lf","lb","rf","rb"),
                                 ("Left forward","Left reverse","Right forward","Right reverse"),
                                 ("#116a94","#44a4bc","#b24d22","#ed9a36")):
        subset = [r for r in data if r["axis"] == axis]
        short = [r for r in subset if r["kind"] == "pulse"]
        print(axis, [sum(int(r["pulse_pass"]) for r in short if int(r["permille"]) == d)
                     for d in (20,30,40,50)])
        for ax, kind, field in zip(axes, ("pulse","step"), ("on_counts","last300ms_rpm")):
            rows = [r for r in subset if r["kind"] == kind]
            u = np.array([float(r["permille"]) for r in rows])
            y = np.array([float(r[field]) for r in rows])
            knots = np.unique(u)
            mean = np.array([y[u == k].mean() for k in knots])
            ax.scatter(u/10, y, color=color, s=18)
            ax.plot(knots/10, mean, color=color, lw=1.6, label=name)
        # Equal weight per duty. Invert the local speed-vs-duty line only inside the measured span.
        slope, bias = np.polyfit(knots, mean, 1)
        old = [r for r in prior if r["trial"].split("_")[1] == axis]
        err = [slope*abs(int(r["applied_permille"]))+bias-abs(float(r["last_300ms_rpm"])) for r in old]
        w.writerow([axis, *[round(x, 4) for x in (mean.min(), mean.max(), 1/slope, -bias/slope,
                    np.mean((u*slope+bias-y)**2)**0.5, np.mean(np.square(err))**0.5)]])
axes[0].set_title("150 ms from rest")
axes[0].set_ylabel("Encoder counts during pulse")
axes[0].axhline(8, color="gray", ls=":", lw=1)
axes[1].set_title("1 s from rest")
axes[1].set_ylabel("Speed magnitude, last 300 ms (rpm)")
for ax in axes:
    ax.set_xlabel("PWM duty (%)")
    ax.grid(alpha=0.16)
    ax.legend(frameon=False)
    ax.spines[["top", "right"]].set_visible(False)
fig.suptitle("MG513P30   /   TB6612      12 V setting   ·   Unloaded wheels")
fig.savefig(root / "low_speed.png", dpi=145)
