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
};
