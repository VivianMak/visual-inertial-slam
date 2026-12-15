#pragma once

inline constexpr bool PLOT = true;
inline constexpr bool PLOT_TEST = false;

// Show the live pop-up windows (depth, feature matches, RANSAC histogram, CloudPeek 3D map).
inline constexpr bool VISUALIZATIONS = true;

// Save the fused map to data/maps/MMDD_HHMMSS.pcd (and the camera path to MMDD_HHMMSS_trajectory.pcd)
// when a run ends. View it again with ./view_map.
inline constexpr bool SAVE_PCD = false;

// Save every pose in pose_history to data/poses/MMDD_HHMMSS.csv when a run ends
// (same timestamp as the map). Read it back with loadPoses () in core/helpers.hpp.
inline constexpr bool SAVE_POSES = true;

// Benchmark PnP translation: during a run, each Enter in the terminal marks one more step of real movement
// along one axis. Saved as data/poses/MMDD_HHMMSS_truth.csv; see benchmark/ground_truth.hpp.
inline constexpr bool RECORD_GROUND_TRUTH = true;
inline constexpr double GROUND_TRUTH_STEP_MM = 50.0;
