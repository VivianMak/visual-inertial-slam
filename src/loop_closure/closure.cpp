#include "loop_closure/closure.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <external_lib/nanoflann.hpp>

#include <cmath>
#include <print>
#include <iostream>

// USAGE
// 1. Create a LoopDetector object
// 2. Pass in pointer to SLAM::pose_history and configurations as necessary
// 3. For each loop just call detected_loop_closure()


namespace LOOP_CLOSURE{

    // PSUEDOCODE
    // build a kd tree with the xyz points?
    // for each new pose after some n frames
    // find the closest pose, but not some n frames behind
    // calculate the shortest euclidean distace to the "closed" point
    // if below some threshold, save a pointer to these two poses as "closed"
    // user can keep recording.

    // TUNEABLE VALUES
    // - DELAY: distace (mm) or frames (secs) until checking for loop closure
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

        const std::deque<Pose>& history = *_cloud.history;

        // Check for delay: distance from the last pose added to the tree
        if (!_cloud.ids.empty()) {
            const Pose& last = history[_cloud.ids.back()];
            if (history[history_idx].euclideanDistance(last) < _config.DISTANCE_DELAY)
                return false;
        }

        // Add index from pose history
        _cloud.ids.push_back(history_idx);
        size_t idx = _cloud.ids.size() - 1;
        _tree->addPoints(idx, idx);

        return true;
    }

    // TODO: CHECK FOR MATCHED FEATURES

    /**
     * Continously check if closest point is within a threshold.
     *
     * @return true if the newest pose closes a loop (match stored in _matched_frame_ids)
     */
    bool LoopDetector::detected_loop_closure(){

        // Check valid pointer to pose history
        if (_cloud.history == nullptr){
            std::cerr << "SLAM node's pose history not connected to loop closure.\n";
            return false;
        }

        const std::deque<Pose>& history = *_cloud.history;

        // Not enough poses yet to lag IGNORE_HISTORY behind (size_t would underflow)
        if (history.size() <= _config.IGNORE_HISTORY) return false;

        // Add point to pose cloud for kd tree, a new iteration
        if (add_point(history.size() - 1 - _config.IGNORE_HISTORY)) {
            // if the new delayed pose is added
            // begin searching for the nearest neighbor 
            // with the most recent recorded pose in pose history

            size_t pose_id = history.size() - 1;

            // Empty variable to hold nearest result
            size_t nearest_idx;
            double nearest_dist_sq;

            // Search in kd-tree
            // The dynamic tree has no knnSearch, only findNeighbors with a result set
            nanoflann::KNNResultSet<double, size_t> result(1);     // num closest
            result.init(&nearest_idx, &nearest_dist_sq);            // Output buffers for point index and squared distance
            _tree->findNeighbors(result, history[pose_id].t.data()); // query point (.data() is Eigen's function that returns a pointer to the first element of the vector's storage)
            size_t found = result.size();

            // Check CLOSURE_DIST_THRESH with closest point (L2_Simple_Adaptor gives squared distance)
            if (found == 1 && nearest_dist_sq <= _config.CLOSURE_DIST_THRESH * _config.CLOSURE_DIST_THRESH){

                // Tree index -> pose_history index
                size_t match_id = _cloud.ids[nearest_idx];

                // Add to matched frames
                _matched_frame_ids.emplace_back(pose_id, match_id);

                // Print to terminal the current pose vs nearest pose
                std::println("[LOOP CLOSURE] Detected with matched frames {} and {}.", pose_id, match_id);
                std::cout << "  Current pose: t: " << history[pose_id].t.transpose() << "\n";
                std::cout << "  Matched pose: t: " << history[match_id].t.transpose() << "\n";
                std::println("  Distance: {} mm", std::sqrt(nearest_dist_sq));

                // Closure detected
                return true;
            }

        } else {
            // Print when translation have not reached DISTANCE_DELAY
            std::println("Camera has not moved far enough for new loop closure query.");
        }

        // No closure detected
        return false;

    }

    /**
     * Forget every indexed pose and match. Tree entries are indices into pose_history,
     * so this must be called whenever pose_history is cleared.
     */
    void LoopDetector::clear(){
        _cloud.ids.clear();
        _matched_frame_ids.clear();
        _tree = std::make_unique<NF_KDTree>(3, _cloud);
    }

} //namespace LOOP_CLOSURE