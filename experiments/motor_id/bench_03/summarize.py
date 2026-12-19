"""Recompute 450 ms plateaus and time to the last encoder transition."""
import csv
from collections import defaultdict
from pathlib import Path

root = Path(__file__).parent
groups = defaultdict(list)
with (root / "trials.csv").open() as f:
    for row in csv.DictReader(f):
        groups[row["trial"]].append(row)

with (root / "summary.csv").open("w", newline="") as f:
    out = csv.writer(f, lineterminator="\n")
    out.writerow("trial permille final_200ms_rpm extra_counts last_edge_ms".split())
    for trial, rows in sorted(groups.items()):
        axis, duty, rep = trial.split("_")
        sign = 1 if axis.endswith("f") else -1
        pos = [sign * int(r["forward_count"]) for r in rows]
        t = [int(r["time_us"]) for r in rows]
        other = "right_count" if axis.startswith("l") else "left_count"
        if any(int(r[other]) for r in rows):
            raise ValueError("other wheel moved")
        stop = len(rows) - 200
        def rpm(end):
            return round((pos[end]-pos[end-40])*60e6/1560/(t[end]-t[end-40]), 2)
        if int(duty):
            i = max(i for i in range(stop+1, len(pos)) if pos[i] != pos[i-1])
            if t[-1]-t[i] < 100000:
                raise ValueError("insufficient stop observation")
            out.writerow([trial,duty,rpm(stop),pos[-1]-pos[stop],round((t[i]-t[stop])/1000,2)])
        else:
            for end in range(210, stop+1, 90):
                out.writerow([trial,abs(int(rows[end-1]["raw_drive"])),rpm(end),"",""])
