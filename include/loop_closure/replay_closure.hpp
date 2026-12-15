#pragma once

// Replay a saved ./slam run (data/poses/MMDD_HHMMSS.csv, see SAVE_POSES) into the loop closure detector.

#include <algorithm>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "core/helpers.hpp"
#include "core/types.hpp"
#include "loop_closure/closure.hpp"
#include "plot/plot.hpp"

namespace LOOP_CLOSURE{

    /**
     * Push saved poses into a LoopDetector one at a time, checking after each one like the SLAM loop.
     * Unlike ./slam it keeps going after a closure, so every closure in the run is found.
     *
     * @param path Pose file written by SAVE_POSES.
     * @param configs Detector configs (mm); the defaults match the live run.
     * @param plot Show the path with each closure drawn as a red line between the matched poses.
     * @return Every closure found: {current pose_history index, matched pose_history index}.
     * @throws std::runtime_error If the pose file can't be read (see loadPoses).
     */
    inline std::vector<std::pair<size_t, size_t>> replayLoopClosure(
        const std::filesystem::path& path, LoopClosureConfigs configs = {}, bool plot = true){

        const std::deque<Pose> saved = loadPoses(path);

        // Same as the SLAM node: push the newest pose to pose_history, then query for loop closure
        std::deque<Pose> history;
        LoopDetector detector(&history, configs);
        for (const Pose& pose : saved){
            history.push_back(pose);
            detector.detected_loop_closure();
        }
        const auto matches = detector.matched_frame_ids();

        if (plot && !history.empty()){
            namespace plt = matplotlibcpp;

            // Closure lines first: plotPoses draws on the same 3D axes, then shows the window
            for (const auto& [current, matched] : matches){
                const Eigen::Vector3d& a = history[current].t;
                const Eigen::Vector3d& b = history[matched].t;
                plt::plot3(std::vector<double>{a.x(), b.x()}, std::vector<double>{a.y(), b.y()},
                           std::vector<double>{a.z(), b.z()}, {{"color", "red"}, {"linewidth", "2"}});
            }

            // Arrows 5% of the path's largest extent, so they suit any path size (poses are in mm)
            Eigen::Vector3d lo = history.front().t, hi = lo;
            for (const Pose& p : history){
                lo = lo.cwiseMin(p.t);
                hi = hi.cwiseMax(p.t);
            }
            const double arrow_length = std::max(0.05 * (hi - lo).maxCoeff(), 1.0);

            // Poses in the kd tree (spaced by DISTANCE_DELAY, lagging IGNORE_HISTORY) vs every pose plotted
            const size_t indexed = detector.cloud().kdtree_get_point_count();

            plotPoses(history, path.filename().string() + ": " + std::to_string(matches.size()) +
                      " loop closures\n" + std::to_string(indexed) + "/" +
                      std::to_string(history.size()) + " poses searchable for closure", arrow_length);
        }

        return matches;
    }

} //namespace LOOP_CLOSURE
