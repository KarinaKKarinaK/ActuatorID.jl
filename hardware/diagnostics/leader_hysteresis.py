import sys, numpy as np
exec(open("hardware/diagnostics/leader_play.py").read().split("grid = ")[0])
up, down, gap_up, gap_down = [], [], [], []
for p in test:
    t, c, q = data[p]
    s = rm.replay(model, delay, t, c, q[0], None)
    e = (s - q)[:, 2]          # model minus real, elbow
    hold_err = (c - q)[:, 2]   # command minus real
    v = np.gradient(q[:, 2], t)
    last = 0
    for i in range(len(t)):
        if abs(v[i]) > 0.05: last = np.sign(v[i])
        elif last:
            (up if last > 0 else down).append(e[i]); (gap_up if last > 0 else gap_down).append(hold_err[i])
f = lambda x: f"{1000*np.mean(x):6.1f} mean, {1000*np.std(x):5.1f} spread, n={len(x)}"
print("model error at rest after moving up:  ", f(up))
print("model error at rest after moving down:", f(down))
print("real arm short of command, after up:  ", f(gap_up))
print("real arm short of command, after down:", f(gap_down))
