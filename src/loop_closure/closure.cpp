#include "loop_closure/closure.hpp"

#include <iostream>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <external_lib/nanoflann.hpp>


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
     * Add points to the KD-Tree
     */
    bool LoopDetector::add_point(size_t history_idx){
        const std::deque<Pose>& history = *_cloud.history;

        // Check for delay
        if (!_cloud.ids.empty()) {
            const Pose& last = history[_cloud.ids.back()];
            if ((history[history_idx].t - last.t).norm() < _config.DISTANCE_DELAY) 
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
    bool detected_loop_closure(){

        // Check valid pointer to pose history
        if (_cloud.hisotry == nullptr){
            std::cerr << "SLAM node's pose history not connected to loop closure.\n";
            break;
        }

        // Add a check for _config distance threshold
        size_t pose_id = history.size();
        double frame_dsitance = history.back().euclidanDistance(history[ids.back()]);
        // todo^ test this line to check its taking the back
        // maybe i have to initalize id with 0,0,0

        if (frame_dsitance > SLAM::_config.DISTANCE_DELAY){

            // Add point to Pose Cloud
            ids.pusback(pose_id);
            _tree.add_point

            // Get closest point
            size_t nearest_idx;
            double nearest_dist_sq;

            size_t found = _tree.knnSearch(
                *_cloud.history[pose_id].t, // query point
                1,                          // num closest
                &nearest_idx,               // Output buffer for point indices
                &nearest_idx_sq             // Output buffer for squared distances
            )

            // Check CLOSURE_DIST_THRESH with closest point
            if (found == 1){
                    return _config.CLOSURE_DIST_THRESH >= *_cloud.history[pose_id].euclideanDistance(*_cloud.history[nearest_idx])
            }
        } else {
            std::println("Camera has not moved far enough for new loop closure query.");
        }

        return false;

    }

} //namespace LOOP_CLOSURE