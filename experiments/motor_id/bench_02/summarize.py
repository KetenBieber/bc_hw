"""Summarise direction-normalised 12 V pulses and rest-to-speed steps."""
import csv
from pathlib import Path
from collections import defaultdict

root = Path(__file__).parent
records = defaultdict(list)
with (root / "trials.csv").open() as f:
    for r in csv.DictReader(f):
        key = r["kind"], r["axis"], int(r["permille"]), int(r["repeat"])
        records[key].append(tuple(int(r[k]) for k in ("us", "left", "right", "raw_drive")))

with (root / "summary.csv").open("w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow("kind axis permille repeat on_counts final50ms_counts tail_counts pulse_pass last300ms_rpm".split())
    for (kind, axis, duty, rep), rows in sorted(records.items()):
        pulse = kind == "pulse"
        end = 70 if pulse else 240
        sign = 1 if axis[1] == "f" else -1
        time, left, right, drive = zip(*rows)
        active, other = (left, right) if axis[0] == "l" else (right, left)
        x = [(a - active[40]) * sign for a in active]
        if (len(rows) != end + 80 or max(map(abs, other)) > 1 or
                any(not 4000 <= b-a <= 6000 for a, b in zip(time, time[1:])) or
                any(v != (-sign*duty if 40 <= i < end else 0) for i, v in enumerate(drive))):
            raise ValueError((kind, axis, duty, rep))
        final = x[end] - x[end-10]
        passed = int(x[end] >= 8 and final >= 2) if pulse else ""
        rpm = "" if pulse else round((x[end]-x[end-60])*60e6/1560/(time[end]-time[end-60]), 2)
        w.writerow([kind, axis, duty, rep, x[end], final, x[-1]-x[end], passed, rpm])
