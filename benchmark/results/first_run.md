# First run: setup, first calibrate, second calibrate (2026-12-29)

A new user's first run, measured in a fresh venv (pip) and an empty Julia depot, Julia code from the
checkout, 3 threads, `nice -n 15`, on a laptop other jobs were using (Apple M-series, Julia 1.13.5 found on
PATH, so no Julia download). Dataset `cagataydev/so101-tic-tac-toe`, already in the Hugging Face cache,
`--model so101` already downloaded: only setup, Julia and the fit are timed.

```sh
benchmark/first_run.sh /tmp/first_run_after              # this checkout
benchmark/first_run.sh /tmp/first_run_before OLD_CHECKOUT # the commit before, for "before"
```

## Seconds

| Step | Before | After |
|---|---|---|
| `actuatorid setup` | 55.7 | 80.2 (Julia 61, Python packages 19) |
| first `calibrate` after setup | 76.5 | 40.1 |
| second `calibrate` | 51.1 | 37.6 |
| first `calibrate`, time outside the fit steps | 22.6 | 3.2 |
| second `calibrate`, time outside the fit steps | 1.6 | 0.6 |

The fit steps themselves ("fitting 3 log(s)" plus "fitting 3 logs one by one") took 51 and 46 s before and
34 and 35 s after with the same Julia code: that difference is the load from other jobs, not this change, so
the last two rows (total minus the timed steps) are the fair comparison.

## Where the time goes

- Julia download (only without a Julia on PATH): 227 MB, 18 s on this connection, several minutes on a slow one.
- Registry, package downloads and Julia start: about 20 s of setup.
- Precompiling 37 packages: 29 s, of which ActuatorID 10 s (this includes `src/precompile.jl`, the
  `@compile_workload` that runs a short six-joint `simulate_arm`, `fit_acceleration` and `fit_arm`) and
  PythonCall 7 s. The rest are ForwardDiff, StaticArrays and juliacall's own dependencies (CondaPkg,
  MicroMamba, JSON, Parsers), which also download the pixi and micromamba artifacts.
- First fit compile: already cached. In the first calibrate the fit is no slower than in the second; in a warm
  process the first `fit_arm` and `simulate_arm` through Python cost 1.1 and 1.9 s more than later calls (the
  small Python-to-Julia wrappers in `core.py`, compiled per process).
- First import of the Python stack in a new venv (pandas, pyarrow, huggingface_hub, mujoco): 17 to 20 s once,
  0.3 s after (bytecode and macOS's first check of each new library). Before this change the first calibrate paid it.

## What changed

`actuatorid setup` now also imports the Python packages calibrate and passport use (one progress line,
"loading the Python packages the commands use"), so the first calibrate after setup starts as fast as the
second. The Julia side was left as it is: the workload already caches the fit's native code, and the Julia
dependencies are all used (ForwardDiff for the Jacobian, StaticArrays for the arm dynamics, TOML, Printf).
Julia code unchanged, so precompile time is unchanged.

Not measured here: a machine without Julia (the download depends on the connection) and slower CPUs, where
precompiling takes longer; the 6 to 14 minutes reported for those were not reproduced on this machine.
