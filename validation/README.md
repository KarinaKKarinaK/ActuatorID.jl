# Validation

Everything here checks the package against an independent physics engine, MuJoCo.
A script moves a robot model and records what a logger on the real arm would see;
the fit never sees MuJoCo's own values, which are written next to the log for comparison.

| File | What it does |
|---|---|
| `mujoco_log.py` | one joint at a time: logs and true values relative to inertia |
| `mujoco_arm.py` | a whole arm: link data (`arm.toml`), reference dynamics (`dynamics.csv`) and a log of all joints moving (`log.csv`) |
| `mujoco_check.py` | puts fitted values back into the model and replays the log |
| `validate.jl`, `validate_arm.jl`, `validate_zoo.jl` | fit the logs and compare with the true values |
| `results/` | the output of those scripts, as quoted in the README |

## Data

| Folder | Model | Kept in the repository |
|---|---|---|
| `data/soft_500hz`, `soft_100hz`, `stock_500hz` | SO-101, one joint at a time | logs and true values |
| `data/arm` | SO-101, whole arm | everything |
| `data/koch` | Koch low-cost arm | everything |
| `data/zoo/*` | nine more arms from MuJoCo Menagerie | link data and reference dynamics; the logs are 0.6 MB each and are made on demand |

## Regenerating

The models are not copied here. Get them first:

```sh
git clone --depth 1 https://github.com/TheRobotStudio/SO-ARM100
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie
```

Then, with `mujoco` and `numpy` installed:

```sh
SO101=SO-ARM100/Simulation/SO101/so101_new_calib.xml
python validation/mujoco_log.py $SO101 validation/data/soft_500hz 500 17.8 0
python validation/mujoco_arm.py $SO101 validation/data/arm 17.8 0 --slow
python validation/mujoco_arm.py mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml validation/data/koch --slow
python validation/mujoco_arm.py mujoco_menagerie/franka_emika_panda/panda_nohand.xml validation/data/zoo/panda
```

and likewise for the other arms: `franka_fr3/fr3.xml`, `universal_robots_ur5e/ur5e.xml`,
`trs_so_arm100/so_arm100.xml`, `ufactory_xarm7/xarm7_nohand.xml`, `kuka_iiwa_14/iiwa14.xml`,
`unitree_z1/z1.xml`, `kinova_gen3/gen3.xml`, `ufactory_lite6/lite6.xml`.

`--slow` also writes `log_slow.csv`, 16 seconds of slow moves that are fitted together
with the fast log; `mujoco_log.py` writes a `*_slow.csv` next to every joint's log.
`validate_arm.jl` saves its starting guess as `start.toml`, which
`benchmark/mujoco_sysid.py` reads so that both tools start from the same values.

The numbers `17.8 0` replace the SO-101 model's stock motor gains with those of its
`joints_properties.xml`. Model versions used: SO-ARM100 at commit `141aea7`, MuJoCo
Menagerie at `526cc49`, MuJoCo 3.10.0.
