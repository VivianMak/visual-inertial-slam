#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "types.hpp"
#include "loop_closure/closure.hpp"

using namespace LOOP_CLOSURE;

TEST(LoopClosure, initalization){

    // When no configs are passed in, its not empty
    std::deque<Pose> history;
    LoopDetector detector(&history);

    EXPECT_EQ(detector.configs().DISTANCE_DELAY, 0.1);
    EXPECT_EQ(detector.configs().IGNORE_HISTORY, 15);
    EXPECT_EQ(detector.configs().CLOSURE_DIST_THRESH, 0.5);
    EXPECT_EQ(detector.configs().CLOSURE_FEATURE_THRES, 50);

    // Starts with no poses
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 0);

    // Able to pass in values for configs
    LoopDetector custom(&history, {
        .DISTANCE_DELAY = 0.25,
        .IGNORE_HISTORY = 30,
        .CLOSURE_DIST_THRESH = 1.0,
        .CLOSURE_FEATURE_THRES = 100
    });

    EXPECT_EQ(custom.configs().DISTANCE_DELAY, 0.25);
    EXPECT_EQ(custom.configs().IGNORE_HISTORY, 30);
    EXPECT_EQ(custom.configs().CLOSURE_DIST_THRESH, 1.0);
    EXPECT_EQ(custom.configs().CLOSURE_FEATURE_THRES, 100);
}

TEST(LoopClosure, adding_points)
{
    std::deque<Pose> history;
    LoopDetector detector(&history);    // DISTANCE_DELAY = 0.1 m

    // Same as the SLAM node: push to pose_history, then try adding the newest pose
    auto add = [&](double x) {
        history.push_back(Pose{.t = Eigen::Vector3d(x, 0, 0)});
        return detector.add_point(history.size() - 1);
    };

    EXPECT_TRUE(add(0.0));      // first pose always added
    EXPECT_FALSE(add(0.05));    // 0.05 m from last added (0.0), skipped
    EXPECT_TRUE(add(0.12));     // 0.12 m from last added (0.0), not from the skipped 0.05
    EXPECT_FALSE(add(0.2));     // 0.08 m from last added (0.12), skipped
    EXPECT_TRUE(add(1.0));

    // All poses stay in history, only the added ones are in the tree
    EXPECT_EQ(history.size(), 5);
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 3);
    EXPECT_EQ(detector.cloud().ids, (std::vector<size_t>{0, 2, 4}));
}

TEST(LoopClosure, rectangle_closure){

    std::deque<Pose> history;
    LoopDetector detector(&history);

    // adjust the detector config IGNORE_HISTORY to be 2

    // Generate poses sunch that you travel in a
    // 2 by 4m rectangle with 1m incremental steps
    // push these poses to history
    // plot this

    // Check size of history - it should be 12 steps total

    std::vector<bool> closures;

    // Loop through the history
    for (size_t i = 0; i < history.size(); i++){
        closure.pushback(detector.detected_loop_closure());
        std::cout << "Iteration " << i << ": " << closure << " \n";
    }

    // Check size of kd tree - it should be 10 nodes
    // The loop closure should be printed

    // Plot poses and 


    // for each point, it should be added to the tree
    // query the last point for detected_loop_closure
    // it should return true and print the matched pose - which is the starting point

}


TEST(LoopClosure, off_rectangle_closure){

    // todo generate a bunch of poses assuming you travel in a 2 by 4m rectangle in 1m increments
    // push these poses to history
    // the very last point should be 0.2m off of the original point to test the kd tree
    // show the plot for this? -  is it possible live.


    // for each point, it should be added to the tree since it is below the distance delay
    // query the last point for detected_loop_closure
    // it should return true and print the matched pose - which is the starting point
    
}