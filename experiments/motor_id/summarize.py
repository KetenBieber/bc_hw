"""Rebuild the bench summary with Python, NumPy, SciPy and Matplotlib."""
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from fit_step import fit_step


def summarize(folder):
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True, sharey=True,
                             layout="constrained")
    fig.suptitle("MG513P30   /   TB6612     |     12 V     ·     Wheels unloaded", size=16)
    with (folder / "summary.csv").open("w", newline="") as f:
        fields = ["trial", "wheel", "applied_permille", "vm_v", "steady_rpm",
                  "tau_s", "delay_s", "rms_counts", "last_300ms_rpm"]
        writer = csv.DictWriter(f, fields)
        writer.writeheader()
        for ax, wheel, name in zip(axes.flat, ["lf", "rf", "lb", "rb"],
                                   ["Left forward", "Right forward",
                                    "Left reverse", "Right reverse"]):
            for duty, color in zip([100, 150, 200], ["#527895", "#078875", "#c95326"]):
                path = folder / f"step_{wheel}_{duty}.csv"
                with path.open() as stream:
                    rows = list(csv.DictReader(stream))
                result = fit_step(rows)
                t = np.array([int(r["time_us"]) for r in rows]) / 1e6
                c = np.array([int(r["forward_count"]) for r in rows]) * 60 / 1560
                t -= t[40]
                result["last_300ms_rpm"] = (c[240] - c[180]) / (t[240] - t[180])
                writer.writerow(dict(trial=path.stem, **result))
                # Display 50 ms averages. Model fit uses original cumulative counts.
                rpm = np.diff(c[::10]) / np.diff(t[::10])
                ax.plot((t[10::10] + t[:-10:10]) / 2, abs(rpm), color=color,
                        label=f"{duty/10:g}%", linewidth=1.9)
            ax.set_title(name, loc="left")
            ax.axvspan(0, 1, color="#888888", alpha=0.07)
            ax.grid(alpha=0.18)
            ax.spines[["top", "right"]].set_visible(False)
            ax.set_ylim(0, 65)
    axes[0, 0].legend(ncol=3, loc="lower center")
    fig.supxlabel("Time from command (s)   /   PWM off at 1.0 s")
    fig.supylabel("Speed magnitude (rpm)   /   50 ms mean")
    fig.savefig(folder / "steps.png", dpi=145)


if __name__ == "__main__":
    summarize(Path(__file__).parent / "bench_01")
