#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>

#include "core/params.hpp"
#include "plot/plot.hpp"
#include "core/types.hpp"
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

TEST(LoopClosure, testing_config_values){

    // Make some fake poses
    Eigen::Quaterniond world_up = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitZ()); // +z

    // 10 linear poses along +x, 1m apart: (0,0,0) -> (9,0,0)
    std::deque<Pose> history = {
        Pose{.time = 0, .q = world_up, .t = Eigen::Vector3d(0, 0, 0)},
        Pose{.time = 1, .q = world_up, .t = Eigen::Vector3d(1, 0, 0)},
        Pose{.time = 2, .q = world_up, .t = Eigen::Vector3d(2, 0, 0)},
        Pose{.time = 3, .q = world_up, .t = Eigen::Vector3d(3, 0, 0)},
        Pose{.time = 4, .q = world_up, .t = Eigen::Vector3d(4, 0, 0)},
        Pose{.time = 5, .q = world_up, .t = Eigen::Vector3d(5, 0, 0)},
        Pose{.time = 6, .q = world_up, .t = Eigen::Vector3d(6, 0, 0)},
        Pose{.time = 7, .q = world_up, .t = Eigen::Vector3d(7, 0, 0)},
        Pose{.time = 8, .q = world_up, .t = Eigen::Vector3d(8, 0, 0)},
        Pose{.time = 9, .q = world_up, .t = Eigen::Vector3d(9, 0, 0)},
    };

    // DISTANCE_DELAY
    // Call add_point directly, so IGNORE_HISTORY plays no part.
    // A pose is only added once it is >= DISTANCE_DELAY (1.5m) from the last added pose.
    // Poses are 1m apart, so every 2nd pose is added.
    {
        LoopDetector detector(&history, {.DISTANCE_DELAY = 1.5});

        for (size_t i = 0; i < history.size(); i++){
            EXPECT_EQ(detector.add_point(i), i % 2 == 0) << "pose " << i;
        }
        EXPECT_EQ(detector.cloud().ids, (std::vector<size_t>{0, 2, 4, 6, 8}));
    }

    // IGNORE_HISTORY
    // DISTANCE_DELAY (0.1m) is below the 1m spacing, so every pose passes the delay check
    // and only IGNORE_HISTORY decides what is in the tree.
    // detected_loop_closure only looks at the newest pose, so push poses in one at a time like the SLAM node.
    // After pushing pose i, the tree holds poses 0 .. i - IGNORE_HISTORY: the newest IGNORE_HISTORY poses are never searched.
    {
        const size_t ignore = 2;
        std::deque<Pose> live_history;
        LoopDetector detector(&live_history, {.DISTANCE_DELAY = 0.1, .IGNORE_HISTORY = ignore});

        for (size_t i = 0; i < history.size(); i++){
            live_history.push_back(history[i]);

            // Straight line: never comes back near an old pose
            EXPECT_FALSE(detector.detected_loop_closure()) << "pose " << i;

            if (i < ignore) {
                EXPECT_TRUE(detector.cloud().ids.empty()) << "pose " << i;
            } else {
                EXPECT_EQ(detector.cloud().ids.back(), i - ignore) << "pose " << i;
                EXPECT_EQ(detector.cloud().kdtree_get_point_count(), i - ignore + 1) << "pose " << i;
            }
        }
    }
}

TEST(LoopClosure, rectangle_closure){

    // Generate poses to make a closed rectangle (Claude)
    // Camera z axis (viewing direction) facing each direction of travel
    using Eigen::Quaterniond, Eigen::Vector3d;
    const Quaterniond face_px = Quaterniond::FromTwoVectors(Vector3d::UnitZ(),  Vector3d::UnitX());  // +x
    const Quaterniond face_py = Quaterniond::FromTwoVectors(Vector3d::UnitZ(),  Vector3d::UnitY());  // +y
    const Quaterniond face_nx = Quaterniond::FromTwoVectors(Vector3d::UnitZ(), -Vector3d::UnitX());  // -x
    const Quaterniond face_ny = Quaterniond::FromTwoVectors(Vector3d::UnitZ(), -Vector3d::UnitY());  // -y

    // 2 by 4m rectangle, 1m steps: (0,0) -> (4,0) -> (4,2) -> (0,2) -> (0,0)
    const std::vector<Pose> rectangle = {
        Pose{.time =  0, .q = face_px, .t = Vector3d(0, 0, 0)},   // start
        Pose{.time =  1, .q = face_px, .t = Vector3d(1, 0, 0)},
        Pose{.time =  2, .q = face_px, .t = Vector3d(2, 0, 0)},
        Pose{.time =  3, .q = face_px, .t = Vector3d(3, 0, 0)},
        Pose{.time =  4, .q = face_px, .t = Vector3d(4, 0, 0)},   // corner
        Pose{.time =  5, .q = face_py, .t = Vector3d(4, 1, 0)},
        Pose{.time =  6, .q = face_py, .t = Vector3d(4, 2, 0)},   // corner
        Pose{.time =  7, .q = face_nx, .t = Vector3d(3, 2, 0)},
        Pose{.time =  8, .q = face_nx, .t = Vector3d(2, 2, 0)},
        Pose{.time =  9, .q = face_nx, .t = Vector3d(1, 2, 0)},
        Pose{.time = 10, .q = face_nx, .t = Vector3d(0, 2, 0)},   // corner
        Pose{.time = 11, .q = face_ny, .t = Vector3d(0, 1, 0)},
        Pose{.time = 12, .q = face_ny, .t = Vector3d(0, 0, 0)},   // back at start -> loop closure
    };

    LoopClosureConfigs configs;
    configs.IGNORE_HISTORY = 2;

    std::deque<Pose> history;
    LoopDetector detector(&history, configs);

    // Plot poses
    if (PLOT_TEST) plotPoses(rectangle, "Rectangle loop", 0.5);

    // Check that its 13 steps total
    EXPECT_EQ(rectangle.size(), 13);

    // Same as the SLAM node: push the newest pose to pose_history, then query for loop closure
    for (size_t i = 0; i < rectangle.size(); i++){
        history.push_back(rectangle[i]);
        bool closure = detector.detected_loop_closure();
        std::cout << "Iteration " << i << ": " << (closure ? "closure" : "none") << "\n";
    }

    // Tree lags IGNORE_HISTORY behind: poses 0..10 are added, 11 and 12 are not
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 11);

    // Only one closure: the last pose (12) matched to the starting pose (0), both at (0,0,0)
    const auto& matches = detector.matched_frame_ids();
    ASSERT_EQ(matches.size(), 1);
    EXPECT_EQ(matches[0].first, 12);
    EXPECT_EQ(matches[0].second, 0);
}


TEST(LoopClosure, off_rectangle_closure){
    // SHOULD BE RIGHT BEFORE THRESHOLD (0.1 off)

    // Generate poses to make a closed rectangle (Claude)
    // Camera z axis (viewing direction) facing each direction of travel
    using Eigen::Quaterniond, Eigen::Vector3d;
    const Quaterniond face_px = Quaterniond::FromTwoVectors(Vector3d::UnitZ(),  Vector3d::UnitX());  // +x
    const Quaterniond face_py = Quaterniond::FromTwoVectors(Vector3d::UnitZ(),  Vector3d::UnitY());  // +y
    const Quaterniond face_nx = Quaterniond::FromTwoVectors(Vector3d::UnitZ(), -Vector3d::UnitX());  // -x
    const Quaterniond face_ny = Quaterniond::FromTwoVectors(Vector3d::UnitZ(), -Vector3d::UnitY());  // -y

    // 2 by 4m rectangle, 1m steps: (0,0) -> (4,0) -> (4,2) -> (0,2) -> (0,0)
    const std::vector<Pose> rectangle = {
        Pose{.time =  0, .q = face_px, .t = Vector3d(0, 0, 0)},   // start
        Pose{.time =  1, .q = face_px, .t = Vector3d(1, 0, 0)},
        Pose{.time =  2, .q = face_px, .t = Vector3d(2, 0, 0)},
        Pose{.time =  3, .q = face_px, .t = Vector3d(3, 0, 0)},
        Pose{.time =  4, .q = face_px, .t = Vector3d(4, 0, 0)},   // corner
        Pose{.time =  5, .q = face_py, .t = Vector3d(4, 1, 0)},
        Pose{.time =  6, .q = face_py, .t = Vector3d(4, 2, 0)},   // corner
        Pose{.time =  7, .q = face_nx, .t = Vector3d(3, 2, 0)},
        Pose{.time =  8, .q = face_nx, .t = Vector3d(2, 2, 0)},
        Pose{.time =  9, .q = face_nx, .t = Vector3d(1, 2, 0)},
        Pose{.time = 10, .q = face_nx, .t = Vector3d(0, 2, 0)},   // corner
        Pose{.time = 11, .q = face_ny, .t = Vector3d(0, 1, 0)},
        Pose{.time = 12, .q = face_ny, .t = Vector3d(0, 0.6, 0)},   // back at start -> loop closure
    };

    LoopClosureConfigs configs;
    configs.IGNORE_HISTORY = 2;

    std::deque<Pose> history;
    LoopDetector detector(&history, configs);

    // Plot poses
    if (PLOT_TEST) plotPoses(rectangle, "Rectangle loop", 0.5);

    // Check that its 13 steps total
    EXPECT_EQ(rectangle.size(), 13);

    // Same as the SLAM node: push the newest pose to pose_history, then query for loop closure
    for (size_t i = 0; i < rectangle.size(); i++){
        history.push_back(rectangle[i]);
        bool closure = detector.detected_loop_closure();
        std::cout << "Iteration " << i << ": " << (closure ? "closure" : "none") << "\n";
    }

    // Tree lags IGNORE_HISTORY behind: poses 0..10 are added, 11 and 12 are not
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 11);

    // Only one closure: the last pose (12) matched to the starting pose (0), both at (0,0,0)
    const auto& matches = detector.matched_frame_ids();
    ASSERT_EQ(matches.size(), 0);
    // EXPECT_EQ(matches[0].first, 12);
    // EXPECT_EQ(matches[0].second, 0);
    
}