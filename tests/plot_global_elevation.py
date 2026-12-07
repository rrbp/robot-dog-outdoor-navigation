"""Plot the exported native GridMap without interpolating unknown cells."""
from pathlib import Path
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


directory = Path(os.environ["MAP_DIRECTORY"])
metadata = json.loads((directory / "native_global_summary.json").read_text())["native_global"]
layout = metadata["layout"][0]
rows, cols = layout[1]["size"], layout[0]["size"]
with np.load(directory / "native_global.npz") as record:
    elevation = record["elevation"].reshape((rows, cols), order="F")
elevation = np.roll(elevation, (-metadata["outer_start_index"], -metadata["inner_start_index"]), axis=(0, 1))
center = np.asarray(metadata["center_xyz"][:2])
length = np.asarray(metadata["length_xy"])
lower, upper = center - length / 2, center + length / 2
x = np.linspace(lower[0], upper[0], rows + 1)
y = np.linspace(lower[1], upper[1], cols + 1)
colors = plt.get_cmap("viridis").copy()
colors.set_bad("white")
fig, axis = plt.subplots(figsize=(7.2, 7.6), constrained_layout=True)
plot = axis.pcolormesh(x, y, np.ma.masked_invalid(elevation[::-1, ::-1].T), cmap=colors, shading="flat", rasterized=True)
axis.set_aspect("equal")
axis.set_xlabel("Map x (m)")
axis.set_ylabel("Map y (m)")
axis.set_title("Native grid_map_pcl elevation (0.10 m cells)\n" +
               os.environ.get("MAP_TITLE", "Saved-data replay | candidate optical extrinsics"), fontsize=11)
fig.colorbar(plot, ax=axis, label="Height z (m)", shrink=0.78)
fig.supxlabel("White: unknown. Saved observations; no independent accuracy ground truth.", fontsize=8)
fig.savefig(directory / "native_global_elevation.png", dpi=170)
plt.close(fig)
print(directory / "native_global_elevation.png")
