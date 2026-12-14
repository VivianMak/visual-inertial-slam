#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>

#include "core/params.hpp"
#include "core/helpers.hpp"
#include "plot/plot.hpp"
#include "core/types.hpp"
#include "loop_closure/closure.hpp"
#include "loop_closure/replay_closure.hpp"

using namespace LOOP_CLOSURE;

TEST(LoopClosure, initalization){

    // When no configs are passed in, it uses the struct's defaults (compared to LoopClosureConfigs{} so retuning doesn't break this)
    std::deque<Pose> history;
    LoopDetector detector(&history);
    const LoopClosureConfigs defaults;

    EXPECT_EQ(detector.configs().DISTANCE_DELAY, defaults.DISTANCE_DELAY);
    EXPECT_EQ(detector.configs().IGNORE_HISTORY, defaults.IGNORE_HISTORY);
    EXPECT_EQ(detector.configs().CLOSURE_DIST_THRESH, defaults.CLOSURE_DIST_THRESH);
    EXPECT_EQ(detector.configs().CLOSURE_FEATURE_THRES, defaults.CLOSURE_FEATURE_THRES);

    // Starts with no poses
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 0);

    // Able to pass in values for configs
    LoopDetector custom(&history, {
        .DISTANCE_DELAY = 250.0,
        .IGNORE_HISTORY = 30,
        .CLOSURE_DIST_THRESH = 1000.0,
        .CLOSURE_FEATURE_THRES = 100
    });

    EXPECT_EQ(custom.configs().DISTANCE_DELAY, 250.0);
    EXPECT_EQ(custom.configs().IGNORE_HISTORY, 30);
    EXPECT_EQ(custom.configs().CLOSURE_DIST_THRESH, 1000.0);
    EXPECT_EQ(custom.configs().CLOSURE_FEATURE_THRES, 100);
}

TEST(LoopClosure, validate_configs){

    // Defaults are valid
    EXPECT_NO_THROW(LoopClosureConfigs{}.validate());

    // Below and exactly at IGNORE_HISTORY * DISTANCE_DELAY (10 * 100 = 1000 mm) is allowed
    LoopClosureConfigs configs{.DISTANCE_DELAY = 100.0, .IGNORE_HISTORY = 10, .CLOSURE_DIST_THRESH = 999.0};
    EXPECT_NO_THROW(configs.validate());
    configs.CLOSURE_DIST_THRESH = 1000.0;
    EXPECT_NO_THROW(configs.validate());

    // Over it throws, and the message names both distances
    configs.CLOSURE_DIST_THRESH = 1001.0;
    try {
        configs.validate();
        FAIL() << "expected std::invalid_argument";
    } catch (const std::invalid_argument& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("1001"), std::string::npos) << message;
        EXPECT_NE(message.find("1000"), std::string::npos) << message;
    }

    // Each side of the product can make it invalid: fewer ignored frames, or a shorter delay
    configs = {.DISTANCE_DELAY = 100.0, .IGNORE_HISTORY = 9, .CLOSURE_DIST_THRESH = 1000.0};
    EXPECT_THROW(configs.validate(), std::invalid_argument);
    configs = {.DISTANCE_DELAY = 99.0, .IGNORE_HISTORY = 10, .CLOSURE_DIST_THRESH = 1000.0};
    EXPECT_THROW(configs.validate(), std::invalid_argument);

    // Zero ignored frames or zero delay leaves no room for any closure radius
    configs = {.DISTANCE_DELAY = 100.0, .IGNORE_HISTORY = 0, .CLOSURE_DIST_THRESH = 1.0};
    EXPECT_THROW(configs.validate(), std::invalid_argument);
    configs = {.DISTANCE_DELAY = 0.0, .IGNORE_HISTORY = 10, .CLOSURE_DIST_THRESH = 1.0};
    EXPECT_THROW(configs.validate(), std::invalid_argument);
}

TEST(LoopClosure, closure_thresh_within_ignored_path){

    std::deque<Pose> history;

    // Defaults must be valid
    EXPECT_NO_THROW((LoopDetector{&history}));

    // Equal to IGNORE_HISTORY * DISTANCE_DELAY is allowed (10 * 100 = 1000 mm)
    EXPECT_NO_THROW((LoopDetector{&history, {.DISTANCE_DELAY = 100.0, .IGNORE_HISTORY = 10, .CLOSURE_DIST_THRESH = 1000.0}}));

    // More than that is rejected
    EXPECT_THROW((LoopDetector{&history, {.DISTANCE_DELAY = 100.0, .IGNORE_HISTORY = 10, .CLOSURE_DIST_THRESH = 1001.0}}),
                 std::invalid_argument);

    // IGNORE_HISTORY = 0 would match the newest pose to itself
    EXPECT_THROW((LoopDetector{&history, {.IGNORE_HISTORY = 0}}), std::invalid_argument);
}

TEST(LoopClosure, adding_points)
{
    std::deque<Pose> history;
    LoopDetector detector(&history, {.DISTANCE_DELAY = 100.0});   // set explicitly, independent of the default

    // Same as the SLAM node: push to pose_history, then try adding the newest pose
    auto add = [&](double x) {
        history.push_back(Pose{.t = Eigen::Vector3d(x, 0, 0)});
        return detector.add_point(history.size() - 1);
    };

    EXPECT_TRUE(add(0.0));      // first pose always added
    EXPECT_FALSE(add(50.0));    // 50 mm from last added (0), skipped
    EXPECT_TRUE(add(120.0));    // 120 mm from last added (0), not from the skipped 50
    EXPECT_FALSE(add(200.0));   // 80 mm from last added (120), skipped
    EXPECT_TRUE(add(1000.0));

    // All poses stay in history, only the added ones are in the tree
    EXPECT_EQ(history.size(), 5);
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 3);
    EXPECT_EQ(detector.cloud().ids, (std::vector<size_t>{0, 2, 4}));
}

TEST(LoopClosure, testing_config_values){

    // Make some fake poses
    Eigen::Quaterniond world_up = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitZ()); // +z

    // 10 linear poses along +x, 1000 mm apart: (0,0,0) -> (9000,0,0)
    std::deque<Pose> history = {
        Pose{.time = 0, .q = world_up, .t = Eigen::Vector3d(0, 0, 0)},
        Pose{.time = 1, .q = world_up, .t = Eigen::Vector3d(1000, 0, 0)},
        Pose{.time = 2, .q = world_up, .t = Eigen::Vector3d(2000, 0, 0)},
        Pose{.time = 3, .q = world_up, .t = Eigen::Vector3d(3000, 0, 0)},
        Pose{.time = 4, .q = world_up, .t = Eigen::Vector3d(4000, 0, 0)},
        Pose{.time = 5, .q = world_up, .t = Eigen::Vector3d(5000, 0, 0)},
        Pose{.time = 6, .q = world_up, .t = Eigen::Vector3d(6000, 0, 0)},
        Pose{.time = 7, .q = world_up, .t = Eigen::Vector3d(7000, 0, 0)},
        Pose{.time = 8, .q = world_up, .t = Eigen::Vector3d(8000, 0, 0)},
        Pose{.time = 9, .q = world_up, .t = Eigen::Vector3d(9000, 0, 0)},
    };

    // DISTANCE_DELAY
    // Call add_point directly, so IGNORE_HISTORY plays no part.
    // A pose is only added once it is >= DISTANCE_DELAY (1500 mm) from the last added pose.
    // Poses are 1000 mm apart, so every 2nd pose is added.
    {
        LoopDetector detector(&history, {.DISTANCE_DELAY = 1500.0});

        for (size_t i = 0; i < history.size(); i++){
            EXPECT_EQ(detector.add_point(i), i % 2 == 0) << "pose " << i;
        }
        EXPECT_EQ(detector.cloud().ids, (std::vector<size_t>{0, 2, 4, 6, 8}));
    }

    // IGNORE_HISTORY
    // DISTANCE_DELAY (100 mm) is below the 1000 mm spacing, so every pose passes the delay check
    // and only IGNORE_HISTORY decides what is in the tree.
    // detected_loop_closure only looks at the newest pose, so push poses in one at a time like the SLAM node.
    // After pushing pose i, the tree holds poses 0 .. i - IGNORE_HISTORY: the newest IGNORE_HISTORY poses are never searched.
    {
        const size_t ignore = 2;
        std::deque<Pose> live_history;
        LoopDetector detector(&live_history, {.DISTANCE_DELAY = 100.0, .IGNORE_HISTORY = ignore});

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

    // 2 by 4 m rectangle in mm, 1000 mm steps: (0,0) -> (4000,0) -> (4000,2000) -> (0,2000) -> (0,0)
    const std::vector<Pose> rectangle = {
        Pose{.time =  0, .q = face_px, .t = Vector3d(0, 0, 0)},   // start
        Pose{.time =  1, .q = face_px, .t = Vector3d(1000, 0, 0)},
        Pose{.time =  2, .q = face_px, .t = Vector3d(2000, 0, 0)},
        Pose{.time =  3, .q = face_px, .t = Vector3d(3000, 0, 0)},
        Pose{.time =  4, .q = face_px, .t = Vector3d(4000, 0, 0)},   // corner
        Pose{.time =  5, .q = face_py, .t = Vector3d(4000, 1000, 0)},
        Pose{.time =  6, .q = face_py, .t = Vector3d(4000, 2000, 0)},   // corner
        Pose{.time =  7, .q = face_nx, .t = Vector3d(3000, 2000, 0)},
        Pose{.time =  8, .q = face_nx, .t = Vector3d(2000, 2000, 0)},
        Pose{.time =  9, .q = face_nx, .t = Vector3d(1000, 2000, 0)},
        Pose{.time = 10, .q = face_nx, .t = Vector3d(0, 2000, 0)},   // corner
        Pose{.time = 11, .q = face_ny, .t = Vector3d(0, 1000, 0)},
        Pose{.time = 12, .q = face_ny, .t = Vector3d(0, 0, 0)},   // back at start -> loop closure
    };

    LoopClosureConfigs configs;
    configs.IGNORE_HISTORY = 2;

    std::deque<Pose> history;
    LoopDetector detector(&history, configs);

    // Plot poses
    if (PLOT_TEST) plotPoses(rectangle, "Rectangle loop", 500);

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


TEST(LoopClosure, clear_resets_detector){

    // 2 by 2 m square in mm, 1000 mm steps, back to the start -> one closure at the last pose
    const std::vector<Eigen::Vector3d> square = {
        {0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}, {2000, 1000, 0}, {2000, 2000, 0},
        {1000, 2000, 0}, {0, 2000, 0}, {0, 1000, 0}, {0, 0, 0},
    };

    LoopClosureConfigs configs;
    configs.IGNORE_HISTORY = 2;

    std::deque<Pose> history;
    LoopDetector detector(&history, configs);

    // Same as the SLAM node: push the newest pose, then query
    auto drive = [&](){
        for (size_t i = 0; i < square.size(); i++){
            history.push_back(Pose{.time = static_cast<double>(i), .t = square[i]});
            detector.detected_loop_closure();
        }
    };

    drive();
    ASSERT_EQ(detector.matched_frame_ids().size(), 1);

    // SLAM's reset_tracking clears pose_history and the detector together
    history.clear();
    detector.clear();
    EXPECT_EQ(detector.cloud().kdtree_get_point_count(), 0);
    EXPECT_TRUE(detector.matched_frame_ids().empty());

    // Same path again: same single closure, so no stale poses were left in the tree
    drive();
    const auto& matches = detector.matched_frame_ids();
    ASSERT_EQ(matches.size(), 1);
    EXPECT_EQ(matches[0].first, 8);
    EXPECT_EQ(matches[0].second, 0);
}

TEST(LoopClosure, off_rectangle_closure){
    // SHOULD BE RIGHT BEFORE THRESHOLD (100 mm off)

    // Generate poses to make a closed rectangle (Claude)
    // Camera z axis (viewing direction) facing each direction of travel
    using Eigen::Quaterniond, Eigen::Vector3d;
    const Quaterniond face_px = Quaterniond::FromTwoVectors(Vector3d::UnitZ(),  Vector3d::UnitX());  // +x
    const Quaterniond face_py = Quaterniond::FromTwoVectors(Vector3d::UnitZ(),  Vector3d::UnitY());  // +y
    const Quaterniond face_nx = Quaterniond::FromTwoVectors(Vector3d::UnitZ(), -Vector3d::UnitX());  // -x
    const Quaterniond face_ny = Quaterniond::FromTwoVectors(Vector3d::UnitZ(), -Vector3d::UnitY());  // -y

    // 2 by 4 m rectangle in mm, 1000 mm steps: (0,0) -> (4000,0) -> (4000,2000) -> (0,2000) -> (0,0)
    const std::vector<Pose> rectangle = {
        Pose{.time =  0, .q = face_px, .t = Vector3d(0, 0, 0)},   // start
        Pose{.time =  1, .q = face_px, .t = Vector3d(1000, 0, 0)},
        Pose{.time =  2, .q = face_px, .t = Vector3d(2000, 0, 0)},
        Pose{.time =  3, .q = face_px, .t = Vector3d(3000, 0, 0)},
        Pose{.time =  4, .q = face_px, .t = Vector3d(4000, 0, 0)},   // corner
        Pose{.time =  5, .q = face_py, .t = Vector3d(4000, 1000, 0)},
        Pose{.time =  6, .q = face_py, .t = Vector3d(4000, 2000, 0)},   // corner
        Pose{.time =  7, .q = face_nx, .t = Vector3d(3000, 2000, 0)},
        Pose{.time =  8, .q = face_nx, .t = Vector3d(2000, 2000, 0)},
        Pose{.time =  9, .q = face_nx, .t = Vector3d(1000, 2000, 0)},
        Pose{.time = 10, .q = face_nx, .t = Vector3d(0, 2000, 0)},   // corner
        Pose{.time = 11, .q = face_ny, .t = Vector3d(0, 1000, 0)},
        Pose{.time = 12, .q = face_ny, .t = Vector3d(0, 600, 0)},   // back at start -> loop closure
    };

    LoopClosureConfigs configs;
    configs.IGNORE_HISTORY = 2;

    std::deque<Pose> history;
    LoopDetector detector(&history, configs);

    // Plot poses
    if (PLOT_TEST) plotPoses(rectangle, "Rectangle loop", 500);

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

TEST(LoopClosure, closure_from_saved_poses){

    // Same workflow as replaying a ./slam run: save poses to a file, then replay it into the detector
    // 2 by 2 m square in mm, back to the start -> one closure at the last pose
    std::deque<Pose> run;
    const std::vector<Eigen::Vector3d> square = {
        {0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}, {2000, 1000, 0}, {2000, 2000, 0},
        {1000, 2000, 0}, {0, 2000, 0}, {0, 1000, 0}, {0, 0, 0},
    };
    for (size_t i = 0; i < square.size(); i++)
        run.push_back(Pose{.time = static_cast<double>(i), .t = square[i]});

    const std::filesystem::path path = std::filesystem::temp_directory_path() / "vio_test_closure_poses.csv";
    ASSERT_TRUE(savePoses(path, run));
    const auto matches = replayLoopClosure(path, {.IGNORE_HISTORY = 2}, PLOT_TEST);
    std::filesystem::remove(path);

    ASSERT_EQ(matches.size(), 1);
    EXPECT_EQ(matches[0].first, 8);
    EXPECT_EQ(matches[0].second, 0);
}
