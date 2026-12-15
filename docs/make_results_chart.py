"""Make docs/real_arm_results.png, the real-arm chart at the top of the README.

    python docs/make_results_chart.py

Needs only matplotlib. Every number is copied from a results file, which names the
script that measured it:
  hardware/results/head_to_head.md                    (the three head-to-head panels)
  hardware/results/so101_learned_policy_both_tools.md (the policy panel)
Error of the real arm to the reference path, all joints, mrad RMS, mean of three rounds.
"""
import matplotlib.pyplot as plt

OURS, STOCK, SYSID, BAM = "#22c55e", "#f59e0b", "#94a3b8", "#3b82f6"
INK, MUTED, GRID = "#111827", "#6b7280", "#e5e7eb"

plt.rcParams["font.family"] = ["Arial", "Helvetica", "DejaVu Sans"]

# (panel title, [(bar label, value, color), ...])
PANELS = [
    ("Follower vs mujoco.sysid", [("Path 1\nsysid", 6.4, SYSID), ("Path 1\nours", 4.3, OURS),
                                  ("Path 2\nsysid", 6.3, SYSID), ("Path 2\nours", 4.3, OURS)]),
    ("Follower vs BAM", [("Path 1\nBAM", 4.9, BAM), ("Path 1\nours", 4.3, OURS),
                         ("Path 2\nBAM", 5.4, BAM), ("Path 2\nours", 4.0, OURS)]),
    ("Leader vs mujoco.sysid", [("Path 1\nsysid", 14.7, SYSID), ("Path 1\nours", 12.5, OURS),
                                ("Path 2\nsysid", 13.3, SYSID), ("Path 2\nours", 11.6, OURS)]),
    ("Policy trained in sim,\nrun on the real follower", [("Stock\nmodel", 25.7, STOCK),
                                                         ("mujoco.sysid", 9.1, SYSID),
                                                         ("Ours", 6.4, OURS)]),
]


def main(path="docs/real_arm_results.png"):
    fig, axes = plt.subplots(1, 4, figsize=(12, 4.2), sharey=True,
                             gridspec_kw={"width_ratios": [4, 4, 4, 3]})
    fig.patch.set_facecolor("white")
    for ax, (title, bars) in zip(axes, PANELS):
        x, gap = [], 0.0
        for i in range(len(bars)):
            if len(bars) == 4 and i == 2:
                gap = 0.5   # space between the two paths
            x.append(i + gap)
        labels, values, colors = zip(*bars)
        ax.bar(x, values, width=0.8, color=colors)
        for xi, v in zip(x, values):
            ax.text(xi, v + 0.4, f"{v:.1f}", ha="center", va="bottom", fontsize=10.5,
                    color=INK)
        ax.set_xticks(x, labels, fontsize=9, color=MUTED)
        ax.set_title(title, fontsize=11, color=INK, loc="left", pad=10)
        ax.set_facecolor("white")
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.tick_params(axis="x", length=0)
        ax.tick_params(axis="y", length=0, colors=MUTED, labelsize=9)
        ax.yaxis.grid(True, color=GRID, lw=0.8)
        ax.set_axisbelow(True)
    axes[0].set_ylim(0, 28)
    axes[0].set_ylabel("error on the real arm, mrad (lower is better)", fontsize=9.5, color=MUTED)
    fig.tight_layout(w_pad=2.0)
    fig.savefig(path, dpi=200, facecolor="white")


if __name__ == "__main__":
    main()
