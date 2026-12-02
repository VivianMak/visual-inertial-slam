#pragma once

#include <deque>
#include <optional>
#include <vector>

#include "types.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <external_lib/nanoflann.hpp>

namespace LOOP_CLOSURE{

    struct LoopClosureConfigs{
        size_t distance_delay;          // meters - some distance between two frames to check for loop closure, avoid constant checking
        size_t ignore_history;          // int - searching for the "closure" wihtin some subset of >n previous frames
        size_t closure_dist_thresh;     // meter - euclidean shortest distance for closure
        size_t closure_feature_thres;   // int - number of matched featuers for closure
    };

    using NF_KDTree = nanoflann::KDTreeSingleIndexIncrementalAdaptor < 
        nanoflann::L2_Simple_Adaptor<double, Pose.t>,
        Pose.t,
        3>

    class LoopDetector{

    public:

        LoopDetector(LoopClosureConfigs c=CONFIGS) : _configs(c) {}


    private:

        const LoopClosureConfigs _configs;

        LOOP_CLOSURE::LoopClosureConfigs CONFIGS {
            .distance_delay = 0.1,  // m
            .ignore_history = 15,   // num frames
            .closure_dist_thresh = 0.5,     // m 
            .closure_feature_thres = 50     // num features
        }



    }; // class LoopDetector

} //namespace LOOP_CLOSURE