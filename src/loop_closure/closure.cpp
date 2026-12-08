#include "loop_closure/closure.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <external_lib/nanoflann.hpp>

#include <print>
#include <iostream>


namespace LOOP_CLOSURE{

    // PSUEDOCODE
    // build a kd tree with the xyz points?
    // for each new pose after some n frames
    // find the closest pose, but not some n frames behind
    // calculate the shortest euclidean distace to the "closed" point
    // if below some threshold, save a pointer to these two poses as "closed"
    // user can keep recording.

    // TUNEABLE VALUES
    // - DELAY: distace (m) or frames (secs) until checking for loop closure
    // - IGNORE_HIST: searching for the "closure" wihtin some subset of >n previous frames
    // - CLOSURE_DIST_THRES: threshold for two frames to count as closure

    // QUESTIONS
    // - how to create clusters of some n frames?
    //      - maybe one big kd tree, but don't actually add the value until the ignore_history count resets

    /**
     * Add points to the KD-Tree. Lags behind to avoid unecessary searching
     * for loop closures with close poses. 
     * 
     * @param history_idx: the index at IGNORE_HISTORY elements behind the pose history
     * 
     * @return true/false of whether points were added to the kd tree
     */
    bool LoopDetector::add_point(size_t history_idx){

        // Check for delay
        if (!_cloud.ids.empty()) {
            const Pose& last = *_cloud.history[history_idx - 1];
            if ((*_cloud.history[history_idx].t - last.t).norm() < _config.DISTANCE_DELAY) 
                return false;
        }

        // Add index from pose history
        _cloud.ids.push_back(history_idx);
        size_t idx = _cloud.ids.size() - 1;
        _tree.addPoints(idx, idx);

        return true;
    }

    /**
     * Continously check if closest point is within a threshold.
     */
    bool LoopDetector::detected_loop_closure(){

        // Check valid pointer to pose history
        if (_cloud.history == nullptr){
            std::cerr << "SLAM node's pose history not connected to loop closure.\n";
            break;
        }

        // Add point to pose cloud for kd tree, a new iteration
        if (LoopDetector::add_point(*_cloud.history->size() - 1 - _config.IGNORE_HISTORY)) {
            // if the new delayed pose is added
            // begin searching for the nearest neighbor 
            // with the most recent recorded pose in pose history

            size_t pose_id = history.size() - 1;

            // Empty variable to hold nearest result
            size_t nearest_idx;
            double nearest_dist_sq;

            // Search in kd-tree
            size_t found = _tree.knnSearch(
                *_cloud.history[pose_id].t.data(), // query point (.data() is Eigen's function that returns a pointer to the first element of the vector's storage)
                1,                          // num closest
                &nearest_idx,               // Output buffer for point indices
                &nearest_idx_sq             // Output buffer for squared distances
            )

            // Check CLOSURE_DIST_THRESH with closest point
            if (found == 1){
                if (_config.CLOSURE_DIST_THRESH >= nearest_dist_sq){

                    // Add to matched frames
                    _matched_frame_ids.emplace_back(pose_id, nearest_idx);

                    // Print to terminal the current pose vs nearest pose
                    std::cout << "[LOOP CLOSURE] Detected with matched frames" << pose_id << "and" << nearest_idx << ".\n";
                    std::cout << "  Current pose: t: " << *_cloud.history[pose_id].t << " .\n";
                    std::cout << "  Matched pose: t: " << *_cloud.history[nearest_idx].t << " .\n";
                    std::cout << "[LOOP CLOSURE] Matched frames resulted in a squared distance of " << nearest_dist_sq << " .\n";

                    // Closure detected
                    return true;
                }
            }

        } else {
            // Print when translation have not reached DISTANCE_DELAY
            std::println("Camera has not moved far enough for new loop closure query.");
        }

        // No closure detected
        return false;

    }

} //namespace LOOP_CLOSURE