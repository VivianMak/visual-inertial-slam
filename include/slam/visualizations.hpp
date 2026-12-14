#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <array>
#include <memory>
#include <string>
#include <vector>
#include "core/types.hpp"

class feature_operations;

struct RansacDiagnostics {
    bool reprojection_error = false; // residuals are pixels when true, otherwise mm
    Eigen::Vector3d hypothesis_mm = Eigen::Vector3d::Zero();
    std::vector<double> residuals;
    std::vector<unsigned char> inliers;
};

struct RansacHistogramBins {
    static constexpr int count = 40;
    std::array<int, count> inliers{};
    std::array<int, count> outliers{};
    double limit = 1.0;
    int overflow = 0;
    int total = 0;
};


RansacHistogramBins binRansacResiduals(
    const RansacDiagnostics& diagnostics, double threshold);
cv::Mat drawRansacHistogram(
    const RansacDiagnostics& diagnostics, double threshold,
    const std::string& message = "");

cv::Mat drawFeatureMatchPreview(
    const cv::Mat& reference, const std::vector<cv::KeyPoint>& reference_keypoints,
    const cv::Mat& current, const std::vector<cv::KeyPoint>& keypoints,
    const std::vector<cv::DMatch>& matches, const std::string& status);
cv::Mat drawMotionMatches(
    const cv::Mat& reference, const std::vector<cv::KeyPoint>& reference_keypoints,
    const cv::Mat& current, const std::vector<cv::KeyPoint>& keypoints,
    const std::vector<cv::DMatch>& matches,
    const std::vector<std::size_t>& inlier_indices, const std::string& status);

// World position in metres -> CloudPeek display position (display x/y/z = world z/y/-x).
// Shared by the live map and utils/view_map.cpp so saved maps look the same as live ones.
inline Eigen::Vector3f toViewerFrame(const Eigen::Vector3f& world_m) {
    return {world_m.z(), world_m.y(), -world_m.x()};
}

// All live rendering stays on the calling (main) thread.
// When disabled, no windows open and every call is a no-op that reports the windows as still open.
class Visualizations {
public:
    explicit Visualizations(bool enabled = true);
    ~Visualizations();
    bool renderOnce();
    bool showDepth(const cv::Mat& depth, double rgb_depth_delta_ms);
    void showWaiting(const cv::Mat& color, bool missing_pose);
    void showMotion(const feature_operations& features);
    void appendPose(const Pose& pose);
    void showMap(const Eigen::Matrix<float,6,Eigen::Dynamic>& world);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
