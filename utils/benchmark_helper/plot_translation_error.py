"""Compare PnP translation along one axis with the steps marked by Enter during a run (RECORD_GROUND_TRUTH).

Usage: python3 utils/benchmark_helper/plot_translation_error.py path/to/MMDD_HHMMSS.csv <x|y|z>
Reads MMDD_HHMMSS_truth.csv next to it. The chosen axis is the one the camera moved along; the other two
are plotted for reference and should stay near 0. For each Enter, the measured position is taken from the
poses in the second before it (the camera was held still). Prints the drift per step and saves the plot
next to the CSV as MMDD_HHMMSS_translation_<axis>.png, then shows it.
"""
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

HOLD_WINDOW_S = 1.0   # poses this long before each Enter count as the hold
AXES = "xyz"
COLORS = {"x": "#2a78d6", "y": "#eb6834", "z": "#1baf7a"}


def main():
    if len(sys.argv) < 3 or sys.argv[2].lower() not in AXES:
        print("Usage: python3 utils/benchmark_helper/plot_translation_error.py path/to/MMDD_HHMMSS.csv <x|y|z>")
        return 1
    path, axis = Path(sys.argv[1]), sys.argv[2].lower()
    truth_path = path.with_name(f"{path.stem}_truth.csv")
    if not truth_path.exists():
        print(f"No steps: {truth_path} not found (run ./slam with RECORD_GROUND_TRUTH = true)")
        return 1

    poses = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
    truth = np.loadtxt(truth_path, delimiter=",", comments="#", ndmin=2)
    time, t = poses[:, 0], poses[:, 1:4].copy()
    a = AXES.index(axis)
    others = [i for i in range(3) if i != a]

    # Hold before each Enter: poses from HOLD_WINDOW_S before it up to the pose it was stamped with
    holds = [(min(int(np.searchsorted(time, t_mark - HOLD_WINDOW_S)), int(i)), int(i)) for t_mark, i, _ in truth]

    # Moved the negative way along the axis: flip it so the steps read positive
    if np.median(t[holds[-1][0]:holds[-1][1] + 1, a]) < 0:
        t[:, a] = -t[:, a]
        print(f"Moved along -{axis}; flipped {axis} so the steps read positive")

    n1, n2 = (AXES[i] for i in others)
    print(f"{path.name}: drift = measured - expected {axis} (mm), mean / median over each hold")
    print(f"  {'step':>4} {'poses':>9} {'expected':>9} {'drift mean':>11} {'drift median':>13} "
          f"{n1 + ' (ref)':>9} {n2 + ' (ref)':>9}")
    for k, ((first, last), (_, _, expected)) in enumerate(zip(holds, truth), 1):
        hold = t[first:last + 1]
        drift = hold[:, a] - expected
        ref = np.median(hold[:, others], axis=0)
        print(f"  {k:>4} {first:>4}-{last:<4} {expected:>9.0f} {drift.mean():>+11.1f} {np.median(drift):>+13.1f} "
              f"{ref[0]:>+9.1f} {ref[1]:>+9.1f}")

    # Measured axis with the marked steps as red points; the other two axes faded for reference
    plt.plot(t[:, a], color=COLORS[axis], marker="o", markersize=3, linewidth=1.5, label=f"measured {axis}")
    for i in others:
        plt.plot(t[:, i], color=COLORS[AXES[i]], linewidth=1, alpha=0.5, label=f"{AXES[i]} (should stay 0)")
    plt.scatter(truth[:, 1], truth[:, 2], color="red", s=40, zorder=3, label="marked step (Enter)")
    plt.axhline(0, color="gray", linewidth=0.8)
    plt.grid(alpha=0.3)
    plt.legend()
    plt.xlabel("Poses")
    plt.ylabel("Translation (mm)")
    plt.title(f"PnP Measured Translation ({axis.upper()} Axis)")

    out = path.with_name(f"{path.stem}_translation_{axis}.png")
    plt.savefig(out, dpi=150)
    print(f"Saved plot to {out}")
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
