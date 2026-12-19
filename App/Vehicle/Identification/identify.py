"""Fit one wheel from manually selected CSV windows. All quantities use output-shaft SI units."""
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from records import require


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def linear_fit(x, y):
    coef, _, rank, _ = np.linalg.lstsq(x, y, rcond=None)
    require(rank == x.shape[1], "insufficient independent operating points")
    return coef


def steady_point(tr):
    dt = np.diff(tr.t)
    omega = tr.theta[-1]/dt.sum()
    volts = np.average(tr.voltage[:-1], weights=dt)
    require(omega*volts > 0, "check direction or stationary window")
    return dict(file=tr.name, start_s=tr.t[0], end_s=tr.t[-1], omega_rad_s=omega, u_v=volts)


def fit_steady(windows):
    pts = [steady_point(tr) for tr in windows]
    require(len(pts) >= 3, "need at least three steady plateaus")
    w = np.array([p["omega_rad_s"] for p in pts])
    u = np.array([p["u_v"] for p in pts])
    x = np.column_stack((np.sign(w), w))
    ks, kv = linear_fit(x, u)
    require(ks >= 0 and kv > 0, "nonphysical steady fit")
    return float(ks), float(kv), pts, rms(u-x @ [ks, kv])


def advance(w, u, dt, ks, kv, ka):
    """Exact constant-voltage interval. Split at zero to change Coulomb friction sign."""
    if w == 0 and abs(u) <= ks:
        return 0., 0.
    equilibrium = (u-math.copysign(ks, w if w else u))/kv
    tau = ka/kv
    if w*equilibrium < 0:
        crossing = tau*math.log1p(-w/equilibrium)
        if crossing <= dt:
            angle = equilibrium*crossing + tau*w
            end, rest = advance(0., u, dt-crossing, ks, kv, ka)
            return end, angle+rest
    change = (equilibrium-w)*(-math.expm1(-dt/tau))
    return w+change, equilibrium*dt-tau*change


def replay(trace, ks, kv, ka, delay_ticks):
    angle = np.zeros(len(trace.t))
    speed = np.zeros(len(trace.t))
    voltage = trace.voltage
    for i, dt in enumerate(np.diff(trace.t)):
        u = voltage[i-delay_ticks] if i >= delay_ticks else 0.
        speed[i+1], step = advance(speed[i], u, dt, ks, kv, ka)
        angle[i+1] = angle[i]+step
    return angle, speed


def fit_ka(trace, ks, kv, delay):
    # Fit cumulative displacement directly. Differencing would amplify encoder quantization.
    theta = trace.theta
    def residual(log_tau):
        ka = kv*math.exp(log_tau[0])
        angle, _ = replay(trace, ks, kv, ka, delay)
        return (angle-theta)[1:]

    initial = (trace.t[-1]-trace.t[0])/10
    result = least_squares(residual, [math.log(initial)])
    require(result.success and np.linalg.norm(result.jac) > 0, "unobservable time constant")
    return kv*math.exp(result.x[0]), rms(result.fun)


def check_start(tr):
    # The trajectory model starts from rest. Keep the pre-step samples.
    active = np.flatnonzero(tr.duty[:-1])
    require(len(active) and active[0] > 0 and np.all(tr.count[:active[0]+1] == tr.count[0]),
            f"{tr.name}: include a stationary zero-command baseline")


def fit_dynamics(base, loaded, ks, kv, max_delay):
    traces = (base, loaded)
    for tr in traces:
        check_start(tr)
        require(np.any(np.diff(tr.count)), f"{tr.name}: no motion")
    require(isinstance(max_delay, int) and 0 <= max_delay < min(len(t.t)-1 for t in traces),
            "invalid delay search range")
    scores = []
    for delay in range(max_delay+1):
        ka0, e0 = fit_ka(base, ks, kv, delay)
        ka1, e1 = fit_ka(loaded, ks, kv, delay)
        scores.append(dict(delay_ticks=delay, ka0=ka0, ka1=ka1,
                           baseline_rmse_rad=e0, loaded_rmse_rad=e1))
    best = min(scores, key=lambda x: x["baseline_rmse_rad"]**2+x["loaded_rmse_rad"]**2)
    return best, scores


@dataclass(frozen=True)
class Model:
    A: float
    B: float
    C: float
    J0: float
    delay_ticks: int

    def torque(self, volts, omega):
        """Net output-shaft torque in N m, before external load. sign(0) = 0."""
        return self.A*volts - self.B*omega - self.C*np.sign(omega)

    def feedforward(self, omega_ref, alpha_ref, added=0.):
        """Reference voltage in V, excluding external load and saturation."""
        return (self.C*np.sign(omega_ref) + self.B*omega_ref +
                (self.J0+added)*alpha_ref)/self.A


def recover_model(ks, kv, best, added):
    diff = best["ka1"]-best["ka0"]
    require(diff > 0, "added inertia did not increase kA; cannot recover torque scale")
    a = added/diff
    return Model(a, a*kv, a*ks, a*best["ka0"], best["delay_ticks"])


def interval_errors(trace, speed, residual, delay):
    # Classify by delayed equivalent voltage and predicted motion, not command sign alone.
    u = np.zeros(len(residual))
    if delay < len(u):
        u[delay:] = trace.voltage[:len(u)-delay]
    moving = speed[:-1] != 0
    accelerating = abs(speed[1:]) > abs(speed[:-1])
    masks = {"drive": (u != 0) & accelerating,
             "slowdown": moving & (u != 0) & ~accelerating,
             "zero_command": moving & (u == 0)}
    return {name: dict(intervals=int(mask.sum()), speed_rmse_rad_s=rms(residual[mask]))
            for name, mask in masks.items() if np.any(mask)}


def validate(trace, model, writer):
    check_start(trace)
    ka = model.J0/model.A
    predicted, speed = replay(trace, model.C/model.A, model.B/model.A, ka, model.delay_ticks)
    dt = np.diff(trace.t)
    measured = np.diff(trace.theta)/dt
    simulated = np.diff(predicted)/dt
    voltage = trace.voltage
    theta = trace.theta
    for i, w in enumerate(measured):
        writer.writerow([trace.name, trace.t[i], trace.count[i], trace.supply[i], trace.duty[i],
                         voltage[i], w, simulated[i], predicted[i+1]-theta[i+1]])
    return dict(file=trace.name, angle_rmse_rad=rms(predicted-trace.theta),
                speed_rmse_rad_s=rms(simulated-measured),
                by_phase=interval_errors(trace, speed, simulated-measured, model.delay_ticks),
                predicted_end_rad_s=float(speed[-1]))


def identify(steady, base, loaded, added_kg_m2, max_delay_ticks, output, checks=()):
    """Use only the supplied windows. Both steps start at rest with the same sampling period."""
    require(math.isfinite(added_kg_m2) and added_kg_m2 > 0, "need known added inertia")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    ks, kv, points, error = fit_steady(steady)
    best, scores = fit_dynamics(base, loaded, ks, kv, max_delay_ticks)
    model = recover_model(ks, kv, best, added_kg_m2)
    validation = write_validation(output, checks, model) if checks else []
    report = dict(steady_points=points, steady_rmse_v=error, kS=ks, kV=kv,
                  steps=[dict(file=t.name, start_s=t.t[0], end_s=t.t[-1]) for t in (base, loaded)],
                  dynamic=best, delay_candidates=scores, added_kg_m2=added_kg_m2, model=asdict(model),
                  delay_s=float(np.median(np.diff(base.t)))*model.delay_ticks,
                  bandwidth_hz=model.B/(2*math.pi*model.J0), validation=validation)
    (output/"model.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


def write_validation(output, checks, model):
    output.mkdir(parents=True, exist_ok=True)
    with (output/"validation.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("trial,t_s,count,supply_voltage,duty_permille,u_v,measured_rad_s,predicted_rad_s,end_error_rad".split(","))
        return [validate(t, model, writer) for t in checks]
