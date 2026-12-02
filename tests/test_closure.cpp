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