#pragma once

#include <Eigen/Geometry>

// Relative motion between two frame
struct Transform{
    double time = 0.0;                                                  // seconds, device clock
    Eigen::Isometry3d trans_mat = Eigen::Isometry3d::Identity();        // rigid transform: rotation + translation
};

// Position of robot in global frame
struct Pose {
    double time = 0.0;                                                  // seconds, device clock
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();              // orientation
    Eigen::Vector3d t = Eigen::Vector3d::Zero();                        // translation

    // Pose -> 4x4 rigid transform, for composing poses / transforming points
    Eigen::Isometry3d toIsometry() const {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = q.toRotationMatrix();
        T.translation() = t;
        return T;
    }

    // 4x4 rigid transform -> Pose (re-normalizes q, so repeated products don't drift off a pure rotation)
    static Pose fromIsometry(double time, const Eigen::Isometry3d& T) {
        return { time, Eigen::Quaterniond(T.linear()).normalized(), T.translation() };
    }

    // TODO write test for this
    // Calculate euclidean distance with current and other translations
    double euclideanDistance(const Pose& other) const {
        // unsquared distance
        return (other.t - t).norm();
    }
};

struct FramePointcloud {
    // Image capture timestamp in seconds on the device clock.
    double time = 0.0;

    // Maps local camera coordinates into the world frame; translation is in mm. 
    Eigen::Matrix4f transformation_matrix =
        Eigen::Matrix4f::Identity();

    // Each column: X, Y, Z, R, G, B; positions in mm.
    Eigen::Matrix<float, 6, Eigen::Dynamic>
        untransformed_frame_pointcloud;

    

    // previous_to_current maps previous camera points into current coordinates.
    // Leave the first frame at identity to define the world origin.
    void setWorldTransform(
        const FramePointcloud& previous,
        const Eigen::Isometry3f& previous_to_current)
    {
        transformation_matrix =
            previous.transformation_matrix *
            previous_to_current.inverse().matrix();
    }

    // Return a world-space copy; preserve local points and RGB.
    Eigen::Matrix<float, 6, Eigen::Dynamic> worldPointCloud() const {
        Eigen::Matrix<float, 6, Eigen::Dynamic> points =
            untransformed_frame_pointcloud;
        points.topRows<3>() =
            ((transformation_matrix.block<3, 3>(0, 0) *
              points.topRows<3>()).colwise() +
             transformation_matrix.block<3, 1>(0, 3)).eval();
        return points;
    }
};