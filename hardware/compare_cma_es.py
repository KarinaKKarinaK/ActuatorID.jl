"""A CMA-ES fit in MuJoCo, the way PACE (https://arxiv.org/abs/2509.06342) fits legged robots.

    pip install cmaes mujoco numpy
    python hardware/compare_cma_es.py so101_new_calib.xml out.toml 1500 log.csv ...   # 1500 s of search

PACE itself runs in Isaac Sim; this is its method written for MuJoCo, not its code: the
same `cmaes` package, scaled bounds and sigma, and the squared angle error. PACE takes the
controller gains as known. An SO-101's are not, so gains, force limit and a delay per joint
are searched as well: 42 values. Logs are cut into 5 s windows that start from the real arm.
"""
import copy
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cmaes
import mujoco
import numpy as np
from mujoco import rollout

sys.path.insert(0, str(Path(__file__).parent))
import replay_mujoco as rm  # noqa: E402
from compare_tool_fits import POSES  # noqa: E402

FIELDS = ["kp", "kv", "damping", "friction", "limit", "delay", "armature"]
LOW = np.log([2, 0.01, 0.005, 0.003, 0.2, 1e-4, 0.002])
HIGH = np.log([200, 10, 3, 1.5, 6, 0.08, 0.06])
STEP, WINDOW, POPULATION, THREADS = 0.002, 5.0, 48, 6
STATE = mujoco.mjtState.mjSTATE_FULLPHYSICS


def windows(path):
    pose = "mid" if "teleop" in path.stem else path.stem.split("_")[1]
    offset = (np.array(POSES[pose]) - np.array([rm.ZERO[n] for n in rm.NAMES])) * 2 * np.pi / 4096
    log = np.genfromtxt(path, delimiter=",", names=True)
    t = log["t"] - log["t"][0]
    commands, angles = (np.column_stack([log[f"{kind}_{n}"] for n in rm.NAMES]) + offset for kind in ("command", "angle"))
    for begin in np.arange(0, t[-1] - 3, WINDOW):
        i, j = np.searchsorted(t, begin), min(len(t) - 1, np.searchsorted(t, begin + WINDOW))
        near = slice(max(0, i - 3), i + 4)
        yield t, commands, t[i], t[i:j] - t[i], angles[i:j], np.polyfit(t[near], angles[near], 1)[0]


def values(x):
    return np.exp(LOW + (x.reshape(len(rm.NAMES), len(FIELDS)) + 1) / 2 * (HIGH - LOW))


class Problem:
    def __init__(self, xml, paths):
        self.windows = [w for path in paths for w in windows(Path(path))]
        self.model, _ = rm.load_model(xml)
        self.model.opt.timestep = STEP
        joints = [self.model.joint(n).id for n in rm.NAMES]
        self.dof, self.address = self.model.jnt_dofadr[joints], self.model.jnt_qposadr[joints]
        self.motor = [self.model.actuator(n).id for n in rm.NAMES]
        self.steps = int(WINDOW / STEP) + 2

    def error(self, x, data):
        kp, kv, damping, friction, limit, delay, armature = values(x).T
        model = copy.copy(self.model)
        model.dof_armature[self.dof], model.dof_damping[self.dof], model.dof_frictionloss[self.dof] = armature, damping, friction
        model.actuator_gainprm[self.motor, 0] = kp
        model.actuator_biasprm[self.motor, 1], model.actuator_biasprm[self.motor, 2] = -kp, -kv
        model.actuator_forcerange[self.motor] = np.column_stack([-limit, limit])
        starts, controls = [], np.zeros((len(self.windows), self.steps, model.nu))
        for k, (t, commands, begin, _, angles, speed) in enumerate(self.windows):
            mujoco.mj_resetData(model, data)
            data.qpos[self.address], data.qvel[self.dof] = angles[0], speed
            state = np.zeros(mujoco.mj_stateSize(model, STATE))
            mujoco.mj_getState(model, data, state, STATE)
            starts.append(state)
            for j, motor in enumerate(self.motor):
                sent = np.searchsorted(t, begin + np.arange(self.steps) * STEP - delay[j], side="right") - 1
                controls[k, :, motor] = commands[np.clip(sent, 0, len(t) - 1), j]
        states, _ = rollout.rollout(model, data, np.array(starts), controls)
        total, count = 0.0, 0
        for path, (_, _, _, t, angles, _) in zip(states, self.windows):
            moved = path[:, 1 + self.address]
            at = np.column_stack([np.interp(t[1:], STEP * np.arange(1, self.steps + 1), moved[:, j]) for j in range(len(rm.NAMES))])
            miss = np.clip(np.nan_to_num(at - angles[1:], nan=1.0), -1, 1)  # a candidate that blows up is just bad
            total, count = total + np.sum(miss**2), count + miss.size
        return total / count


def main():
    xml, out, budget, paths = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4:]
    problem = Problem(xml, paths)
    size = len(rm.NAMES) * len(FIELDS)
    search = cmaes.CMA(mean=np.zeros(size), sigma=0.5, bounds=np.tile([-1.0, 1.0], (size, 1)), seed=0, population_size=POPULATION)
    scratch, began, best, generation = [mujoco.MjData(problem.model) for _ in range(THREADS)], time.time(), (np.inf, None), 0
    with ThreadPoolExecutor(THREADS) as pool:
        while time.time() - began < budget and not search.should_stop():
            candidates = [search.ask() for _ in range(POPULATION)]
            parts = pool.map(lambda k: [problem.error(x, scratch[k]) for x in candidates[k::THREADS]], range(THREADS))
            scores = np.zeros(POPULATION)
            for k, part in enumerate(parts):
                scores[k::THREADS] = part
            search.tell(list(zip(candidates, scores)))
            generation += 1
            if scores.min() < best[0]:
                best = (scores.min(), candidates[int(scores.argmin())])
    joints = [f'[[joint]]\nname = "{n}"\n' + "\n".join(f"{f} = {v:.8g}" for f, v in zip(FIELDS, row)) for n, row in zip(rm.NAMES, values(best[1]))]
    Path(out).write_text("\n\n".join(joints) + "\n")
    print(f"{generation} generations in {time.time() - began:.0f} s, {1000 * np.sqrt(best[0]):.2f} mrad left on the fitted logs")


if __name__ == "__main__":
    main()
