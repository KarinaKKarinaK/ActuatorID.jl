"""Fit what a robot servo really does from logged motion, and use it in MuJoCo.

Using fitted values needs only Python (no Julia):

    from actuatorid.sim import calibrated_model, DelayedCommands
    model, delays = calibrated_model("so101_new_calib.xml")     # values of a real SO-101
    servos = Servos(model, "my_arm.toml")                        # or any MjModel: servos(data, action) before mj_step

Fitting runs in Julia (ActuatorID.jl), which is installed on the first fit:

    import actuatorid
    log = actuatorid.load_log("wrist_roll.csv")                  # columns t, command, angle
    result = actuatorid.fit(log, stiff=True, hold=True)          # a hobby servo
    arm = actuatorid.fit_arm("arm.toml", [log], start)           # a whole arm; arm["mujoco_xml"]
"""

import os

# Set before anything can import juliacall: with more than one Julia thread, a juliacall started without it crashes on the first fit.
os.environ.setdefault("PYTHON_JULIACALL_HANDLE_SIGNALS", "yes")

from .sim import SO101_ACCELERATION, DelayedCommands, FirmwareRamp, Servos, acceleration_limits, apply_values, calibrated_model, load_values, prime, save_values, write_calibrated  # noqa: F401

_JULIA = ("load_log", "fit", "simulate", "fit_arm", "simulate_arm", "compensate", "fit_firmware", "simulate_firmware", "save_firmware", "load_firmware", "jl")


def __getattr__(name):
    # Julia starts only when a fitting function is first used
    if name in _JULIA:
        from . import core

        return getattr(core, name)
    raise AttributeError(f"module 'actuatorid' has no attribute {name!r}")
