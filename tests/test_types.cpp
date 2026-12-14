#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "core/types.hpp"

TEST(TransformType, intialization)
{   
    Transform temp;

    // Check intialized to defualt values
    EXPECT_EQ(temp.time, 0.0);
    EXPECT_TRUE(temp.trans_mat.matrix().isIdentity());

    // Check homogenous
    Eigen::RowVector4d homogenous(0, 0, 0, 1);
    EXPECT_EQ(temp.trans_mat.matrix().row(3), homogenous);

}

TEST(TransformType, matrix_mat)
{   
    Eigen::Matrix3d rotation; // -90 deg about z
    rotation << 0, 1, 0,
                -1, 0, 0,
                0, 0, 1;

    Eigen::Vector3d translation;
    translation << 1, 2, 3;

    // Assign rotation and translation
    Transform temp;
    temp.trans_mat.linear() = rotation;
    temp.trans_mat.translation() = translation;

    Eigen::Matrix4d expected;
    expected << 0, 1, 0, 1,
                -1, 0, 0, 2,
                0, 0, 1, 3,
                0, 0, 0, 1;
    EXPECT_TRUE(temp.trans_mat.matrix().isApprox(expected));

    // Check on point
    Eigen::Vector3d point(1, 0, 0);

    // Rotate and translation a point, R*p + t = (0, -1, 0) + (1, 2, 3)
    EXPECT_TRUE((temp.trans_mat * point).isApprox(Eigen::Vector3d(1, 1, 3)));

    // Translate a point
    EXPECT_TRUE((temp.trans_mat.linear() * point).isApprox(Eigen::Vector3d(0, -1, 0)));

    // Inverse undoes the transform: T^-1 * T = I
    EXPECT_TRUE((temp.trans_mat.inverse() * temp.trans_mat).matrix().isApprox(Eigen::Matrix4d::Identity()));
}

TEST(PoseType, intialization)
{
    Pose pose;

    // Check intialized to defualt values
    EXPECT_EQ(pose.time, 0.0);

    // Identity quaternion is (w, x, y, z) = (1, 0, 0, 0)
    EXPECT_EQ(pose.q.w(), 1.0);
    EXPECT_EQ(pose.q.vec(), Eigen::Vector3d::Zero());
    EXPECT_TRUE(pose.q.toRotationMatrix().isIdentity());

    EXPECT_TRUE(pose.t.isZero());

    // Default pose is the identity transform (world origin)
    EXPECT_TRUE(pose.toIsometry().matrix().isIdentity());
}

TEST(PoseType, helper_funcs)
{
    Eigen::Matrix3d rotation; // -90 deg about z
    rotation << 0, 1, 0,
                -1, 0, 0,
                0, 0, 1;

    Eigen::Vector3d translation(1, 2, 3);

    // toIsometry: q, t -> [R t; 0 0 0 1]
    Pose pose{.time = 1.5, .q = Eigen::Quaterniond(rotation), .t = translation};
    Eigen::Isometry3d T = pose.toIsometry();

    EXPECT_TRUE(T.linear().isApprox(rotation));
    EXPECT_TRUE(T.translation().isApprox(translation));

    // fromIsometry: [R t; 0 0 0 1] -> q, t
    Pose back = Pose::fromIsometry(pose.time, T);

    EXPECT_EQ(back.time, 1.5);
    EXPECT_TRUE(back.q.toRotationMatrix().isApprox(rotation));
    EXPECT_TRUE(back.t.isApprox(translation));
    EXPECT_NEAR(back.q.norm(), 1.0, 1e-12);

    // todo
    // test the euclidean distance starting from 0,0,0
    // apply transformation
    // make sure the euclidean distance is the hypotenuse
}

// TODO
// TEST(FramePointcloud)
// {

// }