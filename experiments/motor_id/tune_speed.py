"""Screen gains against measured step fits and quantised 20 ms speed feedback."""
import csv
import math
from pathlib import Path

root = Path(__file__).parent
with (root / "bench_01/summary.csv").open() as f:
    steps = list(csv.DictReader(f))
with (root / "bench_02/feedforward.csv").open() as f:
    curves = {r["axis"]: r for r in csv.DictReader(f)}


def evaluate(kp, ki):
    scores = []
    peak = []
    for step in steps:
        model = curves[step["trial"].split("_")[1]]
        a, b = float(model["permille_per_rpm"]), float(model["offset_permille"])
        gain = abs(float(step["steady_rpm"])) / (abs(float(step["applied_permille"])) - b)
        decay = math.exp(-0.005 / float(step["tau_s"]))
        for ref in (12, 25, 40):
            pos = [0.0] * 5
            rpm = integral = 0.0
            trace = []
            for i in range(200):
                speed = (round(pos[-1]) - round(pos[-5])) * 60 / (1560 * 0.02)
                error = ref - speed
                # Integrate only near target to avoid startup overshoot.
                base = a * ref + b + kp * error
                if abs(error) < 8 and 0 < base + integral < 200:
                    integral = min(30, max(-30, integral + ki * error * 0.005))
                duty = min(200, max(0, round(base + integral)))
                rpm = decay * rpm + (1-decay) * max(0, duty-b) * gain
                pos.append(pos[-1] + rpm * 1560 * 0.005 / 60)
                trace.append(rpm)
            scores.append(sum(abs(ref-x) for x in trace) / len(trace))
            peak.append(max(trace) - ref)
    return sum(scores)/len(scores), max(peak)


if __name__ == "__main__":
    for kp in (0, 1, 2, 3, 4, 5):
        for ki in (0, 15, 30, 45):
            mae, peak = evaluate(kp, ki)
            print(f"{kp=} {ki=} mean_abs_error={mae:.3f} max_overshoot={peak:.3f} rpm")
