#pragma once

// Plot pose trajectories in 3D with matplotlib-cpp (embeds Python; link Python3::Python).
#define WITHOUT_NUMPY
#include "external_lib/matplotlibcpp.h"

#include <algorithm>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "core/types.hpp"

// Plot the x, y, z positions of a list of poses, joined in order.
// Works with any container of Pose (std::deque<Pose> like SLAM::pose_history, std::vector<Pose>, ...)
// Each pose is drawn as an arrow along its body z axis, the camera's viewing direction (arrow_length in world units):
// first pose green, last pose red, the rest blue. All axes share one scale.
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

    plt::plot3(x, y, z, {{"color", "gray"}, {"linestyle", ":"}});   // dotted path between poses, in order
    plt::scatter(x, y, z, 20.0, {{"color", "gray"}});               // gray dot at each pose position (arrow tail)

    // Orientation: only the body z axis (camera viewing direction). Column 2 of R is body z in the world frame.
    std::vector<double> u, v, w;
    for (const Pose& p : poses) {
        Eigen::Vector3d dir = p.q.toRotationMatrix().col(2);
        u.push_back(dir.x());
        v.push_back(dir.y());
        w.push_back(dir.z());
    }

    // Draw arrows for poses [begin, end) in one color
    auto arrows = [&](size_t begin, size_t end, const std::string& color) {
        if (begin >= end) return;
        auto slice = [&](const std::vector<double>& a) {
            return std::vector<double>(a.begin() + begin, a.begin() + end);
        };
        plt::quiver(slice(x), slice(y), slice(z), slice(u), slice(v), slice(w),
                    {{"color", color}, {"length", std::to_string(arrow_length)}});
    };
    const size_t n = x.size();
    arrows(1, n - 1, "blue");     // middle poses
    arrows(0, 1, "green");        // first pose
    if (n > 1)
        arrows(n - 1, n, "red");  // last pose

    // Equal scale on every axis: a cube around the path (plus arrow length) centered on the data
    auto [x_min, x_max] = std::minmax_element(x.begin(), x.end());
    auto [y_min, y_max] = std::minmax_element(y.begin(), y.end());
    auto [z_min, z_max] = std::minmax_element(z.begin(), z.end());
    double half = std::max({*x_max - *x_min, *y_max - *y_min, *z_max - *z_min}) / 2.0 + arrow_length;
    double cx = (*x_min + *x_max) / 2.0, cy = (*y_min + *y_max) / 2.0, cz = (*z_min + *z_max) / 2.0;
    plt::xlim(cx - half, cx + half);
    plt::ylim(cy - half, cy + half);
    plt::set_zlim(cz - half, cz + half);
    plt::set_aspect_equal();

    plt::xlabel("x (mm)");
    plt::ylabel("y (mm)");
    plt::set_zlabel("z (mm)");
    plt::title(title);
    plt::show();
}