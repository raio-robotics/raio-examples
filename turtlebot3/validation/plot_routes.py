"""Plot the robot position estimates from both Gazebo recordings on the saved map."""

import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.ticker import MultipleLocator
import numpy as np
from PIL import Image
import yaml


def plot(map_file, route_file, raio_run, ros_run, output):
    config = yaml.safe_load(map_file.read_text())
    pixels = np.asarray(Image.open(map_file.with_name(config["image"])).convert("L"))
    height, width = pixels.shape
    xmin, ymin = config["origin"][:2]
    extent = xmin, xmin + width * config["resolution"], ymin, ymin + height * config["resolution"]
    route = json.loads(route_file.read_text())
    figure, axes = plt.subplots(1, 2, figsize=(10.8, 5.0), layout="constrained",
                                sharex=True, sharey=True)
    for ax, path, label, color in zip(
        axes, (raio_run, ros_run), ("Nav2 on Raio", "Stock Nav2 on ROS 2"),
        ("#1d4ed8", "#9a3412"), strict=True,
    ):
        data = json.loads(path.read_text())["results"]
        ax.imshow(pixels, cmap="gray", vmin=0, vmax=255, extent=extent, interpolation="nearest",
                  alpha=0.40)
        for leg in data:
            xy = np.asarray(leg["feedback_path_m"])
            ax.plot(xy[:, 0], xy[:, 1], color=color, linewidth=2.4, zorder=3)
            ax.scatter(*xy[-1], color=color, s=41, zorder=4, edgecolors="white", linewidths=0.65)
        ax.scatter(*route["initial"][:2], marker="s", s=44, color="#0f172a", zorder=4,
                   edgecolors="white", linewidths=0.65)
        for i, (x, y, _) in enumerate(route["goals"], 1):
            ax.add_patch(Circle((x, y), 0.25, fill=False, ec="#0f172a", ls="--", lw=1.10))
            ax.annotate(f"Goal {i}", (x, y), xytext=(-7, 16), textcoords="offset points",
                        ha="right", fontsize=10, color="#0f172a")
        ax.set_title(label, loc="left", fontsize=14, fontweight="semibold", color="#0f172a")
        ax.set(aspect="equal", xlabel="Map x (m)", xlim=(-2.7, 2.8), ylim=(-2.0, 2.35))
        ax.xaxis.set_major_locator(MultipleLocator(1))
        ax.yaxis.set_major_locator(MultipleLocator(1))
        ax.grid(visible=True, alpha=0.16, linewidth=0.6)
        ax.tick_params(colors="#334155", labelsize=9)
        for spine in ax.spines.values():
            spine.set_color("#94a3b8")
    axes[0].set_ylabel("Map y (m)")
    figure.savefig(output, dpi=180, facecolor="white")


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
