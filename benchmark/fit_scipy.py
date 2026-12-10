"""The same fit as ActuatorID.jl, written with NumPy and SciPy, for a speed comparison.

Same model, same solver family and tolerances (Runge-Kutta 5(4), 1e-7), same parameter
transform, same starting point, same optimizer family (L-BFGS). SciPy has no
gradient of an ODE solution, so the optimizer estimates it by finite differences.

    python benchmark/fit_scipy.py benchmark/soft_joint.csv
"""

import sys
import time

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import approx_fprime, minimize

SMOOTHING = 0.05
MAX_DELAY = 0.2
NAMES = ["k", "kv", "b", "c", "limit", "delay"]
# Finite-difference step. With SciPy's default (1.5e-8) the solver error drowns the
# gradient and the optimizer stays at its starting point, so a larger step is used.
FD_STEP = 1e-4


def decode(x):
    values = np.exp(x)
    values[5] = MAX_DELAY / (1 + np.exp(-x[5]))
    return values


def encode(values):
    x = np.log(np.maximum(values, 1e-6))
    share = np.clip(values[5] / MAX_DELAY, 1e-4, 1 - 1e-4)
    x[5] = np.log(share / (1 - share))
    return x


def simulate(p, t, command, angle0):
    k, kv, b, c, limit, delay = p

    def servo(time, state):
        angle, speed = state
        target = np.interp(time - delay, t, command)
        motor = np.clip(k * (target - angle) - kv * speed, -limit, limit)
        return [speed, motor - b * speed - c * np.tanh(speed / SMOOTHING)]

    solution = solve_ivp(servo, (t[0], t[-1]), [angle0, 0.0], t_eval=t, rtol=1e-7, atol=1e-7)
    return solution.y[0] if solution.success and solution.y.shape[1] == len(t) else None


def loss(x, t, command, angle):
    model = simulate(decode(x), t, command, angle[0])
    if model is None:
        return 1e6
    error = np.mean((model - angle) ** 2)
    return error if np.isfinite(error) else 1e6


def main():
    data = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    t, command, angle = data["t"], data["command"], data["angle"]
    start = encode(np.array([150.0, 8.6, 8.6, 0.5, 30.0, 0.01]))

    seconds = min(timed(lambda: simulate(decode(start), t, command, angle[0])) for _ in range(5))
    print(f"one simulation: {1000 * seconds:.1f} ms")

    seconds = min(timed(lambda: approx_fprime(start, loss, FD_STEP, t, command, angle)) for _ in range(3))
    print(f"one gradient: {1000 * seconds:.1f} ms")

    began = time.perf_counter()
    result = minimize(loss, start, args=(t, command, angle), method="L-BFGS-B",
                      options={"maxiter": 500, "eps": FD_STEP})
    seconds = time.perf_counter() - began
    print(f"fit from one start: {seconds:.1f} s, rmse {np.sqrt(result.fun):.5f} rad, {result.nfev} loss evaluations")
    for name, value in zip(NAMES, decode(result.x)):
        print(f"  {name:6s} {value:.5g}")


def timed(call):
    began = time.perf_counter()
    call()
    return time.perf_counter() - began


if __name__ == "__main__":
    main()
