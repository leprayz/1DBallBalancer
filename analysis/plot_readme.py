"""Draw the README plot from the benchmark log, light and dark.

Usage:  python analysis/plot_readme.py
Needs:  numpy, matplotlib
Output: docs/images/bench_light.png, docs/images/bench_dark.png
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
rows = []
for line in (ROOT / "data" / "bench_run1.csv").read_text(encoding="utf-8").splitlines():
    if line[:1].isdigit():
        p = line.split(",")
        rows.append([float(p[k]) for k in (0, 2, 3, 4)])
t, sp, raw, pos = np.array(rows).T
t = (t - t[0]) / 1000

THEMES = {
    "light": dict(bg="#ffffff", text="#1f2328", muted="#59636e", grid="#e4e7eb", ball="#257de0", dots="#b9c0c8"),
    "dark": dict(bg="#0d1117", text="#f0f6fc", muted="#9198a1", grid="#262c34", ball="#338ced", dots="#4d5560"),
}
plt.rcParams["font.family"] = ["Inter", "DejaVu Sans"]

for name, c in THEMES.items():
    fig, ax = plt.subplots(figsize=(10, 4.5), facecolor=c["bg"])
    fig.subplots_adjust(left=0.075, right=0.985, top=0.80, bottom=0.14)
    ax.set_facecolor(c["bg"])
    ax.plot(t, raw, ".", ms=4, color=c["dots"], label="sensor reading")
    ax.plot(t, sp, "--", color=c["muted"], lw=1.8, label="setpoint")
    ax.plot(t, pos, color=c["ball"], lw=2.6, label="Kalman estimate")
    for x, s in ((2, "hold"), (7, "step"), (16, "sine")):
        ax.text(x, 41.5, s, ha="center", color=c["muted"], fontsize=12)
    ax.set(xlim=(0, t[-1]), ylim=(10, 41), xticks=range(0, 21, 5), yticks=range(10, 41, 10))
    ax.set_xlabel("time (s)", color=c["muted"], fontsize=12)
    ax.set_ylabel("ball position (cm)", color=c["muted"], fontsize=12)
    ax.tick_params(length=0, colors=c["muted"], labelsize=12)
    ax.grid(axis="y", color=c["grid"])
    ax.set_axisbelow(True)
    ax.spines[:].set_visible(False)
    fig.text(0.075, 0.935, "Benchmark run on the real balancer", color=c["text"], fontsize=16, fontweight="semibold")
    fig.legend(loc="upper left", bbox_to_anchor=(0.45, 0.995), ncol=3, frameon=False, labelcolor=c["muted"], fontsize=12,
               handlelength=1.6, columnspacing=1.4)
    fig.savefig(ROOT / "docs" / "images" / f"bench_{name}.png", dpi=200, facecolor=c["bg"])
    plt.close(fig)
