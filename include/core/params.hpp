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
inline constexpr bool SAVE_POSES = false;
