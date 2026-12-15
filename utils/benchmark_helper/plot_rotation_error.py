"""Plot PnP yaw for one turn-and-back benchmark run and print its drift metrics.

Usage: python3 utils/benchmark_helper/plot_rotation_error.py path/to/poses.csv <degrees turned>
Saves the plot next to the CSV as <csv name>_<degrees>.png, then shows it.
"""
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

HOLD_STEP_DEG = 2.0   # a held section moves under this much from pose to pose
HOLD_MIN_POSES = 3    # shorter runs are poses caught mid-turn


def measured_yaw(path):
    """Yaw of each pose in degrees: the rotation since the first pose about its camera y axis.
    Flipped if needed so the turn reads positive whichever way the camera went."""
    d = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
    w, x, y, z = d[:, 4], d[:, 5], d[:, 6], d[:, 7]

    # Rotation since the first pose (q0^-1 * q), keeping only its twist about camera y, wrapped into (-180, 180]
    w0, x0, y0, z0 = w[0], -x[0], -y[0], -z[0]
    rel_w = w0 * w - x0 * x - y0 * y - z0 * z
    rel_y = w0 * y - x0 * z + y0 * w + z0 * x
    yaw = np.degrees(2 * np.arctan2(rel_y, rel_w))
    yaw -= 360 * np.ceil((yaw - 180) / 360)

    # Turned the negative way: flip so the turn reads positive, and keep a 180 turn from splitting at -180/180
    if yaw[np.argmax(np.abs(yaw))] < 0:
        yaw = -yaw
    yaw[yaw < -90] += 360
    return yaw


def print_rotation_metrics(path, yaw, yaw_deg):
    """Print the drift (measured - expected yaw) of the three held sections: at the start (expect 0),
    at the target (expect yaw_deg) and back at the start (expect 0). Start is the first held run,
    end is the last, target is the middle run closest to yaw_deg."""
    holds, begin = [], 0
    for i in range(1, len(yaw) + 1):
        if i == len(yaw) or abs(yaw[i] - yaw[i - 1]) > HOLD_STEP_DEG:
            if i - begin >= HOLD_MIN_POSES:
                holds.append((begin, i))
            begin = i
    if len(holds) < 3:
        print(f"Found {len(holds)} held section(s), need 3 (start, target, end) for metrics")
        return

    target = min(holds[1:-1], key=lambda h: abs(yaw[h[0]:h[1]].mean() - yaw_deg))

    print(f"{Path(path).name}: drift = measured - expected yaw (deg)")
    print(f"  {'section':<8} {'poses':>9} {'expected':>9} {'mean':>9} {'median':>9}")
    for name, (b, e), expected in [("start", holds[0], 0.0), ("target", target, yaw_deg), ("end", holds[-1], 0.0)]:
        drift = yaw[b:e] - expected
        print(f"  {name:<8} {b:>4}-{e - 1:<4} {expected:>9.1f} {drift.mean():>+9.2f} {np.median(drift):>+9.2f}")


def plot_rotation_error(path, yaw, yaw_deg):
    """Plot the measured yaw per pose with a red line at yaw_deg; the y axis runs from 0 to yaw_deg + 10."""
    angle = f"{yaw_deg:g}"
    plt.axhline(yaw_deg, color="red", linewidth=1.5)
    plt.plot(yaw, color="#2a78d6", marker="o", markersize=3)
    plt.ylim(min(0.0, yaw.min() - 1.0), yaw_deg + 10.0)
    plt.grid(alpha=0.3)
    plt.xlabel("Poses")
    plt.ylabel("Measured Yaw (Degrees)")
    plt.title(f"PnP Measured Rotation ({angle} Degree Around Yaw)")

    # Save next to the CSV, e.g. data/poses/1214_232130.csv -> data/poses/1214_232130_30.png
    out = Path(path).with_name(f"{Path(path).stem}_{angle}.png")
    plt.savefig(out, dpi=150)
    print(f"Saved plot to {out}")
    plt.show()


def main():
    if len(sys.argv) < 3:
        print("Usage: python3 utils/benchmark_helper/plot_rotation_error.py path/to/poses.csv <degrees turned>")
        return 1
    path, yaw_deg = sys.argv[1], float(sys.argv[2])
    yaw = measured_yaw(path)
    print_rotation_metrics(path, yaw, yaw_deg)
    plot_rotation_error(path, yaw, yaw_deg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
