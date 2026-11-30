#include <gtest/gtest.h>

#include <cmath>

#include "imu/imu.hpp"

TEST(IMU, isometry_quaternion_transform)
{
    // Testing the helper functions in the pose struct

    // Hand-derived fixtures: unit quaternion (w, x, y, z), its rotation matrix, and a translation
    struct Fixture {
        const char* name;
        Eigen::Quaterniond q;
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
    };

    const double s = std::sqrt(0.5);
    const double time = 42.5;

    const Fixture fixtures[] = {
        // 90 deg about +z: x -> y, y -> -x, z -> z
        {"90 deg about z",
         Eigen::Quaterniond(s, 0.0, 0.0, s),
         (Eigen::Matrix3d() << 0, -1, 0,
                               1,  0, 0,
                               0,  0, 1).finished(),
         Eigen::Vector3d(1.0, 2.0, 3.0)},

        // 120 deg about (1,1,1): cyclic axis permutation x -> y -> z -> x, not planar
        {"120 deg about (1,1,1)",
         Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5),
         (Eigen::Matrix3d() << 0, 0, 1,
                               1, 0, 0,
                               0, 1, 0).finished(),
         Eigen::Vector3d(-4.0, 0.5, 7.0)},
    };

    for(const auto& f : fixtures) {
        SCOPED_TRACE(f.name);

        // 4x4 transform: rotation block R, translation column t, bottom row [0 0 0 1]
        Eigen::Matrix4d expected = Eigen::Matrix4d::Identity();
        expected.topLeftCorner<3, 3>() = f.R;
        expected.topRightCorner<3, 1>() = f.t;

        // Pose -> Isometry
        Pose pose{.time = time, .q = f.q, .t = f.t};
        EXPECT_TRUE(pose.toIsometry().matrix().isApprox(expected, 1e-12))
            << "got:\n" << pose.toIsometry().matrix() << "\nexpected:\n" << expected;

        // Isometry -> Pose
        Eigen::Isometry3d T;
        T.matrix() = expected;
        Pose back = Pose::fromIsometry(time, T);

        EXPECT_DOUBLE_EQ(back.time, time);
        EXPECT_TRUE(back.t.isApprox(f.t, 1e-12));
        // q and -q are the same rotation, so compare up to sign
        EXPECT_NEAR(std::abs(back.q.dot(f.q)), 1.0, 1e-12);

        // A matrix that drifted slightly off a pure rotation still gives a unit quaternion
        Eigen::Isometry3d drifted = T;
        drifted.linear() *= 1.01;
        EXPECT_NEAR(Pose::fromIsometry(time, drifted).q.norm(), 1.0, 1e-12);
    }
}

TEST(IMU, rotation_vector_to_matrix){
    // from the imu's raw i,j,k,real readings
    // check if the rotation vector is matched
}

TEST(IMU, update_pose_math){

    // create a simple example starting with pose 0,0,0
    // apply some relative transformation and see if its expected

    // check simple 90, -90, 180 degree turn

    // check that the diagonal is wihtin +-0.05 of 1 for rotations around x,y,z


    // check the trace with the angle calculated
    // check that each column of the rotation matrix adds up to 1
    // 
}


/**
 * TESTS TODO
 * 
 * - isometry to quaternion and back
 * - imu_reading_to_quaternion
 * - rotation matrix to quaternion
 * - simple matrix transformation/multiplcation (in slam)
 * - each column adds up to 1
 */