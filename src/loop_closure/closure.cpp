#include "loop_closure/closure.hpp"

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

    bool detected_loop_closure(){

        return false;

    }

} //namespace LOOP_CLOSURE