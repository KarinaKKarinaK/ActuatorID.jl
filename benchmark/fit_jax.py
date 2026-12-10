"""The same fit as ActuatorID.jl, written with JAX and Diffrax, for a speed comparison.

Same model, same solver (Tsit5) and tolerances (1e-7), same parameter transform and
starting point. JAX differentiates through the solver, so the gradient is exact, as
in Julia. The optimizer is SciPy's L-BFGS-B, fed that gradient. Times are after
compilation; the compile times are printed separately.

    python benchmark/fit_jax.py benchmark/soft_joint.csv

Needs `jax`, `diffrax`, `numpy` and `scipy`.
"""

import sys
import time

import jax

jax.config.update("jax_enable_x64", True)

import diffrax
import jax.numpy as jnp
import numpy as np
from scipy.optimize import minimize

SMOOTHING = 0.05
MAX_DELAY = 0.2
NAMES = ["k", "kv", "b", "c", "limit", "delay"]


def decode(x):
    values = jnp.exp(x)
    return values.at[5].set(MAX_DELAY / (1 + jnp.exp(-x[5])))


def encode(values):
    x = np.log(np.maximum(values, 1e-6))
    share = np.clip(values[5] / MAX_DELAY, 1e-4, 1 - 1e-4)
    x[5] = np.log(share / (1 - share))
    return x


def simulate(p, t, command, angle0):
    k, kv, b, c, limit, delay = p

    def servo(time, state, _):
        angle, speed = state
        target = jnp.interp(time - delay, t, command)
        motor = jnp.clip(k * (target - angle) - kv * speed, -limit, limit)
        return jnp.stack([speed, motor - b * speed - c * jnp.tanh(speed / SMOOTHING)])

    solution = diffrax.diffeqsolve(
        diffrax.ODETerm(servo), diffrax.Tsit5(), t[0], t[-1], dt0=None, y0=jnp.stack([angle0, 0.0]),
        saveat=diffrax.SaveAt(ts=t), stepsize_controller=diffrax.PIDController(rtol=1e-7, atol=1e-7),
        adjoint=diffrax.ForwardMode(), max_steps=200_000)
    return solution.ys[:, 0]


def loss(x, t, command, angle):
    return jnp.mean((simulate(decode(x), t, command, angle[0]) - angle) ** 2)


def timed(call, runs=1):
    best = float("inf")
    for _ in range(runs):
        began = time.perf_counter()
        jax.block_until_ready(call())
        best = min(best, time.perf_counter() - began)
    return best


def main():
    data = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
    t, command, angle = (jnp.asarray(data[name]) for name in ("t", "command", "angle"))
    start = encode(np.array([150.0, 8.6, 8.6, 0.5, 30.0, 0.01]))

    run = jax.jit(lambda x: simulate(decode(x), t, command, angle[0]))
    value = jax.jit(lambda x: loss(x, t, command, angle))
    gradient = jax.jit(jax.jacfwd(lambda x: loss(x, t, command, angle)))

    print(f"compile: simulation {timed(lambda: run(start)):.1f} s, gradient {timed(lambda: gradient(start)):.1f} s")
    value(start)
    print(f"one simulation: {1000 * timed(lambda: run(start), runs=20):.2f} ms")
    print(f"one gradient: {1000 * timed(lambda: gradient(start), runs=20):.2f} ms")

    began = time.perf_counter()
    result = minimize(lambda x: float(value(x)), start, jac=lambda x: np.asarray(gradient(x)),
                      method="L-BFGS-B", options={"maxiter": 500})
    seconds = time.perf_counter() - began
    print(f"fit from one start: {1000 * seconds:.0f} ms, rmse {np.sqrt(result.fun):.5f} rad, {result.nfev} loss evaluations")
    for name, found in zip(NAMES, np.asarray(decode(jnp.asarray(result.x)))):
        print(f"  {name:6s} {found:.5g}")


if __name__ == "__main__":
    main()
