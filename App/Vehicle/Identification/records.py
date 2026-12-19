"""Plot J-Scope CSV files without choosing intervals or fitting a model."""
import csv
from dataclasses import dataclass
import json
from pathlib import Path
import re

import numpy as np


def require(condition, message):
    if not condition:
        raise ValueError(message)


@dataclass
class Trace:
    name: str
    t: np.ndarray
    count: np.ndarray
    supply: np.ndarray
    duty: np.ndarray
    rpm: np.ndarray
    counts_per_turn: int

    @property
    def voltage(self):
        return self.supply * self.duty / 1000

    @property
    def theta(self):
        return (self.count-self.count[0]) * (2*np.pi/self.counts_per_turn)

    def window(self, start_s, end_s):
        # Retain the actual sample times and the endpoint for the last displacement.
        require(self.t[0] <= start_s < end_s <= self.t[-1], "window outside recording")
        i, j = np.searchsorted(self.t, start_s), np.searchsorted(self.t, end_s, side="right")
        require(j-i >= 2, "need two samples")
        part = slice(i, j)
        return Trace(self.name, self.t[part], self.count[part], self.supply[part],
                     self.duty[part], self.rpm[part], self.counts_per_turn)


def load_csv(path, counts_per_turn=1560):
    path = Path(path)
    require(counts_per_turn > 0, "invalid encoder resolution")
    fields = ("elapsed_us", "encoder_count", "supply_voltage", "duty_permille", "speed_rpm")
    lines = path.read_text(encoding="utf-8-sig").splitlines()
    header = next((i for i, line in enumerate(lines) if all(k in line.lower() for k in fields[:4])), None)
    require(header is not None, f"{path}: missing one of {fields[:4]}")
    sep = max(",;\t", key=lines[header].count)
    reader = csv.reader(lines[header:], delimiter=sep)
    names = [re.findall(r"\w+", cell.lower()) for cell in next(reader)]
    indices = []
    for field in fields:
        hits = [i for i, words in enumerate(names) if field in words]
        require(len(hits) == 1 or (not hits and field == "speed_rpm"), f"check column {field}")
        if hits:
            indices.append(hits[0])
    samples = []
    for row in reader:
        if not row:
            continue
        try:
            values = [float(row[i]) for i in indices]
        except (ValueError, IndexError) as exc:
            raise ValueError(f"{path}:{header+reader.line_num}: invalid sample") from exc
        if samples and values[0] == samples[-1][0]:
            samples[-1] = values
        else:
            samples.append(values)
    require(len(samples) >= 2 and np.isfinite(samples).all(), "need finite samples")
    data = np.array(samples).T
    us, count, supply, duty = data[:4]
    require(np.all(np.diff(us) > 0), "time reset: export one run at a time")
    require(np.all(abs(duty) <= 1000), "expected signed permille")
    t = us / 1e6
    rpm = data[4] if len(data) == 5 else np.r_[0, np.diff(count)/np.diff(t)*60/counts_per_turn]
    return Trace(path.name, t, count, supply, duty, rpm, counts_per_turn)


def plot(traces, output):
    runs = [dict(name=r.name, data=np.column_stack((r.t, r.supply, r.voltage, r.count,
                                                     r.rpm, r.duty)).tolist()) for r in traces]
    require(runs, "no recordings")
    page = Path(__file__).with_name("review.html").read_text(encoding="utf-8-sig")
    payload = json.dumps(runs, allow_nan=False).replace("<", "\\u003c")
    Path(output).write_text(page.replace("/*DATA*/null", payload), encoding="utf8")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+", type=Path)
    args = parser.parse_args()
    output = args.csv[0].with_suffix(".html")
    require(not output.exists(), f"{output} already exists")
    plot([load_csv(path) for path in args.csv], output)
