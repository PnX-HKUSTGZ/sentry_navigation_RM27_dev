import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle

mpl.font_manager.fontManager.addfont("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf")
mpl.rcParams.update(
    {
        "font.family": ["DejaVu Sans", "Droid Sans Fallback"],
        "axes.unicode_minus": False,
        "font.size": 10,
        "text.color": "#15304a",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.edgecolor": "#bbcbd7",
        "xtick.color": "#395773",
        "ytick.color": "#395773",
    }
)
import sys
from score import score

result = score(sys.argv[1])
z = np.load(sys.argv[1])
t, x, y, yaw = z["truth"].T
t -= result["start_s"]
p = np.c_[x, y]
v = np.linalg.norm(np.diff(p, axis=0), axis=1) / np.diff(t)
fig = plt.figure(figsize=(10, 7), layout="constrained")
gs = fig.add_gridspec(2, 1, height_ratios=[3.2, 1])
ax = fig.add_subplot(gs[0])
b = fig.add_subplot(gs[1])
ax.set_title(
    "四标绕行    /    Gazebo 实际轨迹    ·    实车导航链路  /  固定 30° 雷达",
    loc="left",
    weight="bold",
    fontsize=15,
    pad=15,
)
for i, (u, w) in enumerate(z["posts"]):
    ax.add_patch(Circle((u, w), 0.54, color="#fdefda"))
    ax.scatter(u, w, s=80, c="#cb5827", marker="D", zorder=6)
    ax.text(u - 0.32 * np.sign(u), w, str(i + 1), ha="center", va="center", weight="bold")
line = LineCollection(
    np.stack([p[:-1], p[1:]], axis=1),
    cmap="viridis",
    norm=mpl.colors.Normalize(0, 3),
    linewidth=4,
    capstyle="round",
)
line.set_array(v)
ax.add_collection(line)
fig.colorbar(line, ax=ax, pad=0.01, shrink=0.81, label="实测速度 (m/s)")
for a in np.diff(np.r_[0, result["apex_s"], result["enter_s"]]) * 0.5 + np.r_[0, result["apex_s"]]:
    k = np.argmin(abs(t - a))
    ax.annotate(
        "",
        p[k + 3],
        p[k - 3],
        arrowprops=dict(arrowstyle="-|>", color="#102943", lw=2, mutation_scale=16),
    )
ax.text(-3, -2.40, "起点 · 车头朝左", ha="center")
ax.annotate("", (-3.50, -2), (-3, -2), arrowprops=dict(arrowstyle="-|>", color="#ce5123", lw=2))
ax.text(3, 2.25, "终点", ha="center")
ax.plot(*z["path"].T, color="#64748b", ls="--", lw=1.4, zorder=4, label="规划中心线")
ax.set(xlim=(-4.3, 4.3), ylim=(-2.6, 2.65), aspect="equal", ylabel="纵向 (m)")
ax.set_axisbelow(True)
ax.grid(alpha=0.14)
ax.legend(loc="upper center", frameon=False)
b.plot(t[:-1], v, c="#117b86", lw=1.7)
b.fill_between(t[:-1], v, color="#117b86", alpha=0.11)
for i, k in enumerate(z["apex"]):
    a = t[np.linalg.norm(p - z["path"][k], axis=1).argmin()]
    b.axvline(a, color="#cb5827", lw=0.9, ls="--")
    b.text(a, 0.46, "  " + str(i + 1), color="#a0451e")
b.axvline(result["enter_s"], color="#204269", ls=":")
b.text(result["enter_s"] - 0.2, 0.38, "进入终点", ha="right")
b.set(xlim=(0, t[-1]), ylim=(0, 3.25), xlabel="仿真时间 (s)", ylabel="速度 (m/s)")
b.grid(alpha=0.15)
fig.savefig(sys.argv[2], dpi=155)
