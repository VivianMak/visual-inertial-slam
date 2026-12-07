#pragma once

// Plot pose trajectories in 3D with matplotlib-cpp (embeds Python; link Python3::Python).
#define WITHOUT_NUMPY
#include "external_lib/matplotlibcpp.h"

#include <string>
#include <vector>

#include <Eigen/Dense>

#include "types.hpp"

// Plot the x, y, z positions of a list of poses, joined in order.
// Works with any container of Pose (std::deque<Pose> like SLAM::pose_history, std::vector<Pose>, ...)
// Each pose is drawn as a blue arrow along its body z axis, the camera's viewing direction (arrow_length in world units).
template <typename Poses>
void plotPoses(const Poses& poses, const std::string& title = "Pose trajectory", double arrow_length = 0.2)
{
    namespace plt = matplotlibcpp;

    std::vector<double> x, y, z;
    for (const Pose& p : poses) {
        x.push_back(p.t.x());
        y.push_back(p.t.y());
        z.push_back(p.t.z());
    }
    if (x.empty()) return;

    plt::plot3(x, y, z, {{"color", "gray"}});          // path between poses, in order

    // Orientation: only the body z axis (camera viewing direction). Column 2 of R is body z in the world frame.
    std::vector<double> u, v, w;
    for (const Pose& p : poses) {
        Eigen::Vector3d dir = p.q.toRotationMatrix().col(2);
        u.push_back(dir.x());
        v.push_back(dir.y());
        w.push_back(dir.z());
    }
    plt::quiver(x, y, z, u, v, w, {{"color", "blue"},
                                   {"length", std::to_string(arrow_length)}});

    plt::xlabel("x");
    plt::ylabel("y");
    plt::set_zlabel("z");
    plt::title(title);
    plt::show();
}
