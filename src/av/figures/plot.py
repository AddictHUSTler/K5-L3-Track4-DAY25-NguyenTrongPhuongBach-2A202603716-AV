"""CTE rms theo trễ actuator, mỗi luật lái một đường, vẽ từ results/delay_sweep.csv (TN A).

Chạy từ src/av/:  python figures/plot.py
"""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
rows = list(csv.DictReader(open(HERE.parent / "results" / "delay_sweep.csv", encoding="utf-8")))

LINES = [("pure_pursuit", "", "pure pursuit"), ("stanley", "", "Stanley"),
         ("mpc", "", "MPC"), ("mpc", "comp", "MPC bù trễ")]
fig, axes = plt.subplots(1, 3, figsize=(12, 3.8), sharey=True)
for ax, v in zip(axes, ("15", "23", "30")):
    for kind, comp, label in LINES:
        pts = sorted((float(r["delay"]), float(r["cte_rms"]), r["completed"] == "1") for r in rows
                     if r["kind"] == kind and r["v_set"] == v and bool(r["comp_delay"]) == bool(comp))
        if not pts:
            continue
        x, y, ok = zip(*pts)
        line, = ax.plot(x, y, "-o", label=label)
        bad = [(a, b) for a, b, c in zip(x, y, ok) if not c]
        if bad:
            ax.plot(*zip(*bad), "x", color=line.get_color(), markersize=10, mew=2)
    ax.set_yscale("log")
    ax.set_title(f"v = {v} m/s")
    ax.set_xlabel("trễ actuator τ (s)")
    ax.set_xticks([0, 0.1, 0.2, 0.3])
    ax.grid(alpha=0.3)
axes[0].set_ylabel("CTE rms (m, thang log)")
axes[0].legend(title="dấu x: off_road", fontsize=8)
fig.suptitle("TN A · CTE rms theo trễ, đường trống, seed tuning đầu tiên (mô phỏng AV-SIM)")
fig.tight_layout()
fig.savefig(HERE / "cte_vs_delay.png", dpi=110)
