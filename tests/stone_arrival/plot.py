"""Plot the static reference grid, recorded path and recorded TF/feedback poses."""
import json
from math import cos, sin
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch, Polygon
import matplotlib.pyplot as plt
import numpy as np

OUT = Path("runs/stone_arrival")


def main():
    font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    matplotlib.rcParams["font.family"] = "Noto Sans CJK JP"
    data = json.loads((OUT / "summary.json").read_text())
    source = np.load(data["static_costmap_source"])
    costs = source["data"]
    info = json.loads(str(source["metadata_json"]))
    origin = info["origin"]["position"]
    res = info["resolution"]
    extent = [origin["x"], origin["x"] + res * info["size_x"],
              origin["y"], origin["y"] + res * info["size_y"]]
    grid = np.select([costs == 255, costs == 254, costs > 0], [3, 2, 1])
    colors = ["#fdfcf8", "#f0dcc3", "#555c64", "#dce0e4"]
    fig, ax = plt.subplots(figsize=(9.0, 7.4), layout="constrained")
    ax.imshow(grid, origin="lower", extent=extent, interpolation="nearest", cmap=ListedColormap(colors))
    ax.add_patch(Polygon(data["semantic_vertices"], fill=False, ls=":", lw=2.0,
                         edgecolor="#796182", label="石柱标注边界"))
    live = np.array(data["last_smoothed_path_xy"])
    track = np.array(data["terminal_feedback_xy"])
    ax.plot(*live.T, color="#226f9d", lw=2.8, label="最后一条现场规划  17:22:09")
    ax.plot(*track.T, color="#be4938", lw=2.3, label="实际轨迹  17:21:45–17:22:18")
    failure, abort = data["tf_samples"]
    goal = data["goal"]
    for p, marker, color in [(failure, "o", "#be4938"), (abort, "X", "#be4938"),
                             (goal, "*", "#123d5a")]:
        ax.scatter(p["x"], p["y"], marker=marker, color=color, s=110, zorder=5,
                   edgecolor="white", linewidth=0.8)
    for p, theta, color in [(abort, abort["yaw_rad"], "#be4938"), (goal, goal["yaw"], "#123d5a")]:
        ax.annotate("", xy=(p["x"] + 0.73 * cos(theta), p["y"] + 0.73 * sin(theta)),
                    xytext=(p["x"], p["y"]), arrowprops={"arrowstyle": "->", "lw": 2, "color": color})
    ax.annotate("首次规划失败", xy=(failure["x"], failure["y"]), xytext=(-7.9, -0.7),
                arrowprops={"arrowstyle": "-", "color": "#875140"}, color="#743d32")
    ax.annotate("任务终止", xy=(abort["x"], abort["y"]), xytext=(-6.7, 2.0),
                arrowprops={"arrowstyle": "-", "color": "#875140"}, color="#743d32")
    ax.annotate("导航目标", xy=(goal["x"], goal["y"]), xytext=(-0.8, 5.0),
                arrowprops={"arrowstyle": "-", "color": "#123d5a"}, color="#123d5a",
                bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.92, "pad": 2.5})
    ax.plot([abort["x"], goal["x"]], [abort["y"], goal["y"]], ls="--", lw=1, color="#59636b", alpha=0.7)
    ax.text(-3.2, 1.8, "直线 5.02 m", fontsize=10, color="#343f48",
            bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.87, "pad": 2.5})
    ax.set(xlim=(-9.0, 0.6), ylim=(-1.5, 5.9), xlabel="map x (m)", ylabel="map y (m)", aspect="equal")
    ax.set_title("中部石柱导航末段", loc="left", fontsize=18, pad=25, fontweight="bold")
    ax.text(0, 1.012, "2026-11-11  上海时间  /  底图为静态代价地图", transform=ax.transAxes,
            fontsize=10, color="#4d5763")
    handles, _ = ax.get_legend_handles_labels()
    handles += [Patch(facecolor=c, edgecolor="#9c9c9c", label=n) for c, n in zip(colors,
                ["静态空闲", "静态膨胀", "静态占用", "未知"])]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=3,
              frameon=False, fontsize=9)
    fig.savefig(OUT / "stone_approach.png", dpi=180, facecolor="white")


if __name__ == "__main__":
    main()

