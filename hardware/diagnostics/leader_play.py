# gear play probe: commands through a play operator (dead band of width 2b), b chosen on training logs
import sys, glob, numpy as np
from pathlib import Path
sys.path.insert(0, "hardware")
import replay_mujoco as rm
XML = "/Users/karina/code/models/SO-ARM100/Simulation/SO101/so101_new_calib.xml"
POSES = {"mid": [2047,1400,2500,2047,2047,2047], "high": [2047,1700,2200,2047,2047,2047], "side": [2500,1400,2500,2300,2047,2047]}
SIX = ["mid_small","mid_big","mid_random1","high_big","side_big","high_random1"]
train = [f"hardware/logs_leader/so101leader_{m}.csv" for m in SIX]
test = [p for p in sorted(glob.glob("hardware/logs_leader/so101leader_*.csv")) if Path(p).stem.split("so101leader_")[1] not in SIX]
model, delay = rm.load_model(XML, "hardware/results/so101leader_calibrated_6logs.toml")

def play(x, b):
    y = np.empty_like(x); y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = min(max(y[i-1], x[i] - b), x[i] + b)
    return y

def load(p):
    pose = Path(p).stem.split("_")[1]
    off = (np.array(POSES[pose]) - np.array([rm.ZERO[n] for n in rm.NAMES])) * 2*np.pi/4096
    L = np.genfromtxt(p, delimiter=",", names=True)
    return L["t"], np.column_stack([L[f"command_{n}"] for n in rm.NAMES]) + off, np.column_stack([L[f"angle_{n}"] for n in rm.NAMES]) + off
data = {p: load(p) for p in train + test}

def errors(paths, b):  # b: per joint half-width, rad
    out = []
    for p in paths:
        t, c, q = data[p]
        c2 = np.column_stack([play(c[:, j], b[j]) for j in range(6)])
        out.append((rm.replay(model, delay, t, c2, q[0], None) - q)[:, :5])
    E = np.concatenate(out); return np.sqrt((E**2).mean(0))

grid = [0, 0.002, 0.004, 0.008, 0.012, 0.016, 0.024]
base_tr, base_te = errors(train, [0]*6), errors(test, [0]*6)
chosen = [0.0]*6
for j in range(5):  # joint by joint, on the training logs only
    best = min(grid, key=lambda b: errors(train, [b if k == j else chosen[k] for k in range(6)])[j])
    chosen[j] = best
te = errors(test, chosen)
print("chosen half-width (mrad):", [round(1000*b, 1) for b in chosen[:5]])
print("held-out per joint, no play:", np.round(1000*base_te, 1), "all", round(1000*np.sqrt((base_te**2).mean()), 1))
print("held-out per joint, play:   ", np.round(1000*te, 1), "all", round(1000*np.sqrt((te**2).mean()), 1))
