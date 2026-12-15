"""Heatmap of the median PnP yaw drift in the docs/Benchmarking.md table.

Reads the table straight from the doc, so update the table and rerun:
    python3 utils/benchmark_helper/plot_benchmark_heatmap.py
Saves media/benchmark/pnp_yaw_heatmap.png.
"""
import re
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
DOC = ROOT / "docs" / "Benchmarking.md"
OUT = ROOT / "media" / "benchmark" / "pnp_yaw_heatmap.png"
SECTIONS = ["Start (0°)", "At target", "Back at 0°"]


def read_table():
    """Turn labels and the median drift per section from the '| Turn | Run | ...' table (cells are 'mean / median')."""
    turns, medians = [], []
    for line in DOC.read_text().replace("−", "-").splitlines():
        m = re.match(r"\|\s*(\d+)°\s*\|[^|]*\|(.*)\|\s*$", line)
        if m:
            turns.append(f"{m.group(1)}°")
            medians.append([float(cell.split("/")[1]) for cell in m.group(2).split("|")])
    return turns, np.array(medians)


def main():
    turns, median = read_table()
    limit = np.ceil(np.abs(median).max())

    fig, ax = plt.subplots(figsize=(5, 0.5 * len(turns) + 1.2))
    im = ax.imshow(median, cmap="coolwarm", vmin=-limit, vmax=limit, aspect="auto")
    for r in range(len(turns)):
        for c in range(len(SECTIONS)):
            ax.text(c, r, f"{median[r, c]:+.2f}", ha="center", va="center")

    ax.set_xticks(range(len(SECTIONS)), SECTIONS)
    ax.set_yticks(range(len(turns)), turns)
    ax.set_ylabel("Turn")
    ax.set_title("PnP Yaw Drift, Median (Degrees)")
    fig.colorbar(im, ax=ax, label="drift (°)")
    fig.tight_layout()
    fig.savefig(OUT, dpi=150)
    print(f"Saved heatmap to {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
