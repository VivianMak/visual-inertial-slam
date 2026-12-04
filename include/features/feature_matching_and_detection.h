#pragma once

#include <opencv2/opencv.hpp>
#include <Eigen/Geometry>
#include "../types.hpp"
#include "pointcloud_fusion.hpp"
#include "../slam/visualizations.hpp"
#include "depthai/depthai.hpp"
#include <memory>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>
#include <utility>

namespace feature_input {
inline Eigen::Matrix3d intrinsics(const std::vector<std::vector<float>>& K) {
    if (K.size() != 3 || K[0].size() != 3 ||
        K[1].size() != 3 || K[2].size() != 3)
        throw std::invalid_argument("Expected 3x3 camera intrinsics");
    Eigen::Matrix3d matrix;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            matrix(r, c) = K[r][c];
    return matrix;
}
inline void validate(const std::shared_ptr<dai::ImgFrame>& color,
                     const std::shared_ptr<dai::ImgFrame>& depth,
                     const std::optional<Pose>& pose) {
    if (!color || !depth || !pose)
        throw std::invalid_argument("Color, depth, and IMU pose are required");
}
}

// Recoverable failure: keep the last successful reference frame.
class MotionEstimationError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

namespace feature_motion_detail {
inline constexpr std::size_t minimum_pnp_inliers = 6;

struct PnPMotion {
    bool solved = false;
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    std::vector<std::size_t> inliers;
    RansacDiagnostics diagnostics;
};

// The 3D points are in the previous camera frame (mm), and pixels are in
// the current undistorted image. The result maps previous -> current.
inline PnPMotion estimatePnPRansac(
    const std::vector<cv::Point3f>& previous_points,
    const std::vector<cv::Point2f>& current_pixels,
    const Eigen::Matrix3d& K, double reprojection_threshold_px = 3.0)
{
    if (previous_points.size() != current_pixels.size() || !K.allFinite() ||
        K(0,0) <= 0 || K(1,1) <= 0 ||
        !std::isfinite(reprojection_threshold_px) || reprojection_threshold_px <= 0)
        throw std::invalid_argument("Invalid PnP correspondences, intrinsics, or threshold");
    PnPMotion result;
    result.diagnostics.reprojection_error = true;
    // Six correspondences/inliers provide a conservative minimum for this test.
    if (previous_points.size() < minimum_pnp_inliers) return result;
    cv::Mat camera(3,3,CV_64F);
    for (int r=0; r<3; ++r)
        for (int c=0; c<3; ++c) camera.at<double>(r,c)=K(r,c);
    // Images are already undistorted, so distortion coefficients are empty.
    cv::Mat rvec, tvec, inlier_indices, rotation;
    try {
        if (!cv::solvePnPRansac(previous_points,current_pixels,camera,cv::noArray(),
                rvec,tvec,false,200,static_cast<float>(reprojection_threshold_px),
                0.99,inlier_indices,cv::SOLVEPNP_EPNP) ||
            !cv::checkRange(rvec) || !cv::checkRange(tvec)) return result;
        // OpenCV returns an axis-angle vector; the cloud transform needs a 3x3 rotation.
        cv::Rodrigues(rvec,rotation);
        if (!cv::checkRange(rotation)) return result;
        for (int r=0; r<3; ++r) {
            for (int c=0; c<3; ++c)
                result.transform(r,c)=static_cast<float>(rotation.at<double>(r,c));
            result.transform(r,3)=static_cast<float>(tvec.at<double>(r));
            result.diagnostics.hypothesis_mm(r)=tvec.at<double>(r);
        }
        // Keep OpenCV's inlier indices for match coloring and the histogram.
        result.diagnostics.inliers.assign(previous_points.size(),0);
        for (int i=0; i<static_cast<int>(inlier_indices.total()); ++i) {
            const auto index=static_cast<std::size_t>(inlier_indices.at<int>(i));
            result.inliers.push_back(index);
            result.diagnostics.inliers.at(index)=1;
        }
        // Histogram residuals are reprojection distances in pixels, not millimetres.
        std::vector<cv::Point2f> projected;
        cv::projectPoints(previous_points,rvec,tvec,camera,cv::noArray(),projected);
        for (std::size_t i=0; i<projected.size(); ++i)
            result.diagnostics.residuals.push_back(cv::norm(projected[i]-current_pixels[i]));
        result.solved=result.inliers.size()>=minimum_pnp_inliers && result.transform.allFinite();
    } catch (const cv::Exception&) {
        // Degenerate geometry is a recoverable tracking failure.
        result.solved=false;
    }
    return result;
}

}

class feature_operations {
public:
    // Actual motion-estimation pair, with inliers green and outliers orange.
    const cv::Mat& motionVisualization() const { return motion_preview; }
    const cv::Mat& ransacHistogram() const { return ransac_histogram; }

    // Visual descriptor matches only: independent of depth and IMU availability.
    cv::Mat drawFeatureMatches(const cv::Mat& frame) {
        if (frame.empty() || (frame.type() != CV_8UC3 && frame.type() != CV_8UC1))
            throw std::invalid_argument("Expected a BGR or grayscale image");
        cv::Mat gray, descriptors, visualization;
        if (frame.channels() == 3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        else gray = frame;
        std::vector<cv::KeyPoint> keypoints;
        orb->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);

        const auto matches = matchDescriptors(previewDescriptors, descriptors);
        visualization=drawFeatureMatchPreview(previewGray,previewKeypoints,
            gray,keypoints,matches,
            "Descriptor matches: "+std::to_string(matches.size())+
            " | current keypoints: "+std::to_string(keypoints.size()));

        previewGray = gray.clone();
        previewDescriptors = descriptors.clone();
        previewKeypoints = std::move(keypoints);
        return visualization;
    }

    // Accept DepthAI frames directly; convert inputs inside this header.
    std::pair<Eigen::Matrix4f, Eigen::Vector3f> get_transformation_matrix(
        const std::shared_ptr<dai::ImgFrame>& frame,
        const std::shared_ptr<dai::ImgFrame>& depth,
        const std::optional<Pose>& latest,
        const std::vector<std::vector<float>>& K,
        const Eigen::Matrix3d& camera_from_imu,
        double reprojection_threshold_px = 3.0)
    {
        feature_input::validate(frame, depth, latest);
        return get_transformation_matrix(
            frame->getCvFrame(), depth->getFrame(), *latest,
            feature_input::intrinsics(K), camera_from_imu, reprojection_threshold_px);
    }

    // PnP experiment: rotation and translation come from visual correspondences.
    // IMU arguments are retained for compatibility; they do not constrain PnP.
    // Images must be undistorted/aligned, with K matching their geometry.
    // Returns previous-camera -> current-camera; translation is in mm.
    // First call establishes the reference and returns identity.
    // Failed estimates throw and retain the last successful reference.
    std::pair<Eigen::Matrix4f, Eigen::Vector3f> get_transformation_matrix(
        const cv::Mat& frame,
        const cv::Mat& depth,
        const Pose& latest,
        const Eigen::Matrix3d& K,
        const Eigen::Matrix3d& /*camera_from_imu*/,
        double reprojection_threshold_px = 3.0)
    {
        motion_preview.release();
        RansacDiagnostics waiting;
        waiting.reprojection_error = true;
        ransac_histogram = drawRansacHistogram(waiting,reprojection_threshold_px,
            reference_time ? "Waiting for depth-backed matches" : "Waiting for second tracked frame");
        if (frame.empty() || (frame.type() != CV_8UC3 && frame.type() != CV_8UC1) ||
            depth.empty() || depth.type() != CV_16UC1 || frame.size() != depth.size())
            throw std::invalid_argument("Expected aligned image and uint16 depth in mm");
        if (!K.allFinite() || K(0,0) <= 0 || K(1,1) <= 0 ||
            !std::isfinite(reprojection_threshold_px) || reprojection_threshold_px <= 0)
            throw std::invalid_argument("Invalid intrinsics or PnP reprojection threshold");
        // Never save an all-zero first frame as the permanent tracking reference.
        if (cv::countNonZero(depth) == 0)
            throw MotionEstimationError("Depth map has 0 valid pixels; reference not updated");

        // Detect at the original resolution so keypoint pixels index aligned depth.
        cv::Mat gray;
        if (frame.channels() == 3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        else gray = frame;
        std::vector<cv::KeyPoint> keypoints;
        cv::Mat descriptors;
        orb->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);

        makeMotionVisualization(gray, keypoints, {}, {},
            reference_time ? "Motion reference -> current" : "Initializing reference");

        if (!reference_time) {
            if (descriptors.rows < 2)
                throw MotionEstimationError("Cannot initialize: fewer than 2 feature descriptors");
            bool has_depth_feature = false;
            for (const auto& keypoint : keypoints) {
                Eigen::Vector3d point;
                if (backProject(keypoint.pt, depth, K, point)) {
                    has_depth_feature = true;
                    break;
                }
            }
            if (!has_depth_feature)
                throw MotionEstimationError("Cannot initialize: no features with valid depth");
        }

        // The first accepted frame defines the origin. Later frames estimate
        // previous-camera -> current-camera motion with OpenCV PnP RANSAC.
        Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
        if (reference_time) {
            if (previousDescriptors.empty() || descriptors.rows < 2)
                throw MotionEstimationError("Not enough descriptors to estimate motion");
            const auto matches = matchDescriptors(previousDescriptors, descriptors);
            std::vector<cv::Point3f> previous_points;
            std::vector<cv::Point2f> current_pixels;
            std::vector<cv::DMatch> depth_matches;
            // Only the reference pixel needs depth: the current match stays 2D.
            for (const auto& match : matches) {
                Eigen::Vector3d before;
                if (!backProject(previousKeypoints[match.queryIdx].pt,
                                 previousDepth, previousK, before)) continue;
                previous_points.emplace_back(static_cast<float>(before.x()),
                    static_cast<float>(before.y()),static_cast<float>(before.z()));
                current_pixels.push_back(keypoints[match.trainIdx].pt);
                depth_matches.push_back(match);
            }

            const auto motion = feature_motion_detail::estimatePnPRansac(
                previous_points,current_pixels,K,reprojection_threshold_px);
            ransac_histogram = drawRansacHistogram(motion.diagnostics,reprojection_threshold_px,
                "PnP needs at least 6 depth-backed correspondences");
            makeMotionVisualization(gray, keypoints, depth_matches, motion.inliers,
                std::string(motion.solved ? "PnP ACCEPTED" : "PnP REJECTED") +
                " | 3D-2D pairs=" + std::to_string(previous_points.size()) +
                " inliers=" + std::to_string(motion.inliers.size()) +
                " | ref age=" + std::to_string(latest.time - *reference_time) + " s");
            if (!motion.solved)
                throw MotionEstimationError(
                    "PnP motion rejected: descriptor matches=" + std::to_string(matches.size()) +
                    ", valid previous-depth pairs=" + std::to_string(previous_points.size()) +
                    ", RANSAC inliers=" + std::to_string(motion.inliers.size()) +
                    " (need at least 6 within " +
                    std::to_string(reprojection_threshold_px) + " pixels)");
            transform = motion.transform;
        }
        // Commit the reference only after a successful estimate. A rejected
        // frame must not become the starting point for the next transform.
        motion_reference_gray = gray.clone();
        previousDescriptors = descriptors.clone();
        previousKeypoints = std::move(keypoints);
        previousDepth = depth.clone();
        reference_time = latest.time;
        previousK = K;
        return {transform, Eigen::Vector3f(transform.block<3, 1>(0, 3))};
    }

    void reset() {
        ransac_histogram.release();
        motion_reference_gray.release();
        motion_preview.release();
        previewGray.release();
        previewDescriptors.release();
        previewKeypoints.clear();
        reference_time.reset();
        previousDepth.release();
        previousDescriptors.release();
        previousKeypoints.clear();
    }

private:
    cv::Mat motion_reference_gray, motion_preview, ransac_histogram;
    // Descriptor-only previews have their own reference so viewing them cannot
    // change the motion estimator's last accepted frame.
    cv::Mat previewGray, previewDescriptors;
    std::vector<cv::KeyPoint> previewKeypoints;
    cv::Ptr<cv::ORB> orb = cv::ORB::create(1000);
    cv::BFMatcher matcher{cv::NORM_HAMMING, false};
    cv::Mat previousDepth, previousDescriptors;
    std::vector<cv::KeyPoint> previousKeypoints;
    std::optional<double> reference_time;
    Eigen::Matrix3d previousK;

    // Lowe's ratio test removes ambiguous matches in each direction; requiring
    // mutual agreement prevents several reference features sharing one match.
    std::vector<cv::DMatch> matchDescriptors(const cv::Mat& reference,
                                            const cv::Mat& current) {
        std::vector<cv::DMatch> matches;
        if (reference.rows < 2 || current.rows < 2) return matches;
        std::vector<std::vector<cv::DMatch>> forward, backward;
        matcher.knnMatch(reference, current, forward, 2);
        matcher.knnMatch(current, reference, backward, 2);
        const auto passesRatio = [](const auto& candidates) {
            return candidates.size() >= 2 &&
                   candidates[0].distance < 0.75f*candidates[1].distance;
        };
        for (const auto& candidates : forward) {
            if (!passesRatio(candidates)) continue;
            const auto& match = candidates[0];
            const auto& reverse = backward[match.trainIdx];
            if (passesRatio(reverse) && reverse[0].trainIdx == match.queryIdx)
                matches.push_back(match);
        }
        return matches;
    }

    void makeMotionVisualization(
        const cv::Mat& gray, const std::vector<cv::KeyPoint>& keypoints,
        const std::vector<cv::DMatch>& matches,
        const std::vector<std::size_t>& inlier_indices, const std::string& status)
    {
        motion_preview=drawMotionMatches(motion_reference_gray,previousKeypoints,
            gray,keypoints,matches,inlier_indices,status);
    }

    // Convert pixel coordinates and valid Z depth into camera-local XYZ in mm.
    static bool backProject(const cv::Point2f& pixel, const cv::Mat& depth,
                            const Eigen::Matrix3d& K, Eigen::Vector3d& point) {
        const int u = cvRound(pixel.x), v = cvRound(pixel.y);
        if (u < 0 || v < 0 || u >= depth.cols || v >= depth.rows) return false;
        const auto z = depth.at<uint16_t>(v,u);
        if (!z) return false;
        point << (pixel.x-K(0,2))*z/K(0,0),
                 (pixel.y-K(1,2))*z/K(1,1), z;
        return true;
    }
};

inline FramePointcloud toFramePointCloud(
    const cv::Mat& color,
    const cv::Mat& depth,
    const Pose& imu_pose,
    const Eigen::Matrix3d& K,
    const Eigen::Matrix4f& matrix)
{
    // Floating depth maps, when provided, are also expressed in mm.
    if (color.empty() || color.type() != CV_8UC3 || depth.empty() ||
        (depth.type() != CV_16UC1 && depth.type() != CV_32FC1) ||
        color.size() != depth.size() || !K.allFinite() || K(0,0) <= 0 || K(1,1) <= 0)
        throw std::invalid_argument("Expected aligned BGR and uint16/float depth in mm");
    FramePointcloud frame;
    frame.imu_pose = imu_pose;
    frame.transformation_matrix = matrix;

    const double fx = K(0, 0);
    const double fy = K(1, 1);
    const double cx = K(0, 2);
    const double cy = K(1, 2);

    // Allocate the maximum size, then trim away columns with undefined depth.
    auto& points = frame.untransformed_frame_pointcloud;
    points.resize(6, static_cast<Eigen::Index>(depth.total()));

    Eigen::Index count = 0;
    for (int v = 0; v < depth.rows; ++v) {
        for (int u = 0; u < depth.cols; ++u) {
            const float Z = depth.type() == CV_16UC1 ?
                static_cast<float>(depth.at<uint16_t>(v,u)) : depth.at<float>(v,u);
            if (!std::isfinite(Z) || Z <= 0.0f) continue;

            // Back-project only defined, positive camera-local depths.
            const float X = static_cast<float>((u - cx) * Z / fx);
            const float Y = static_cast<float>((v - cy) * Z / fy);
            const cv::Vec3b bgr = color.at<cv::Vec3b>(v, u);

            // Each column is [X, Y, Z, R, G, B]; OpenCV color arrives as BGR.
            points.col(count++) <<
                X, Y, Z,
                static_cast<float>(bgr[2]),
                static_cast<float>(bgr[1]),
                static_cast<float>(bgr[0]);
        }
    }

    points.conservativeResize(Eigen::NoChange, count);
    return frame;
}

inline FramePointcloud toFramePointCloud(
    const std::shared_ptr<dai::ImgFrame>& color,
    const std::shared_ptr<dai::ImgFrame>& depth,
    const std::optional<Pose>& imu_pose,
    const std::vector<std::vector<float>>& K,
    const Eigen::Matrix4f& matrix)
{
    feature_input::validate(color, depth, imu_pose);
    return toFramePointCloud(color->getCvFrame(), depth->getFrame(),
                             *imu_pose, feature_input::intrinsics(K), matrix);
}
