#pragma once

#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "core/types.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <external_lib/nanoflann.hpp>

namespace LOOP_CLOSURE{

    // Tuneable configurations
    struct LoopClosureConfigs{
        double DISTANCE_DELAY = 0.1;            // meters - some distance between two frames to check for loop closure, avoid constant checking
        size_t IGNORE_HISTORY = 15;             // int - searching for the "closure" wihtin some subset of >n previous frames
        double CLOSURE_DIST_THRESH = 0.5;       // meter - euclidean shortest distance for closure
        size_t CLOSURE_FEATURE_THRES = 50;      // int - number of matched featuers for closure
    };

    // NanoFlann KD-Tree Usage

    // maybe need to move this to types
    // nanoflann dataset adaptor: exposes the xyz translation of the indexed poses to the kd tree
    // Tree point i is history[ids[i]], so poses live only in SLAM's pose_history
    struct PoseCloud{
        const std::deque<Pose>* history = nullptr;  // SLAM's pose_history
        std::vector<size_t> ids;                    // pose_history indices added to the tree

        size_t kdtree_get_point_count() const { return ids.size(); }

        double kdtree_get_pt(size_t idx, size_t dim) const { return (*history)[ids[idx]].t[dim]; }

        // false: let nanoflann compute the bounding box itself
        template <class BBOX>
        bool kdtree_get_bbox(BBOX&) const { return false; }
    };

    // Dynamic tree so poses can be added one at a time with addPoints(i, i)
    using NF_KDTree = nanoflann::KDTreeSingleIndexDynamicAdaptor<
        nanoflann::L2_Simple_Adaptor<double, PoseCloud, double, size_t>,
        PoseCloud,
        3,
        size_t
    >;

    class LoopDetector{

    public:

        LoopDetector(const std::deque<Pose>* history, LoopClosureConfigs c = {})
            : _config(c), _cloud{history} {}

        
        // Variable getters
        const LoopClosureConfigs& configs() const { return _config; }
        const PoseCloud& cloud() const { return _cloud; }

        // Index pose_history[history_idx] in the tree, unless it is within DISTANCE_DELAY of the last added pose
        // Returns whether the pose was added
        bool add_point(size_t history_idx);

        bool detected_loop_closure();

        // Every closure found so far: {current pose_history index, matched pose_history index}
        const std::vector<std::pair<size_t, size_t>>& matched_frame_ids() const { return _matched_frame_ids; }

    private:

        const LoopClosureConfigs _config;

        // _cloud must be declared before _tree: the tree holds a reference to it
        PoseCloud _cloud;
        NF_KDTree _tree{3, _cloud};

        // Storing a list of matched frames (current frame, matched to previous frame)
        std::vector<std::pair<size_t, size_t>> _matched_frame_ids;

    }; // class LoopDetector

} //namespace LOOP_CLOSURE
