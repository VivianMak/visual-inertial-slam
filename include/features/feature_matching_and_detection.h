#pragma once

#include <opencv2/opencv.hpp>
#include <Eigen/Geometry>
#include "../types.hpp"
#include "depthai/depthai.hpp"
#include <memory>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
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

class feature_operations {
public:
    // Visual descriptor matches only: independent of depth and IMU availability.
    cv::Mat drawFeatureMatches(const cv::Mat& frame) {
        if (frame.empty() || (frame.type() != CV_8UC3 && frame.type() != CV_8UC1))
            throw std::invalid_argument("Expected a BGR or grayscale image");
        cv::Mat gray, descriptors, visualization;
        if (frame.channels() == 3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        else gray = frame;
        std::vector<cv::KeyPoint> keypoints;
        orb->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);

        std::vector<cv::DMatch> matches;
        if (!previewDescriptors.empty() && descriptors.rows >= 2) {
            std::vector<std::vector<cv::DMatch>> forward, backward;
            matcher.knnMatch(previewDescriptors, descriptors, forward, 2);
            matcher.knnMatch(descriptors, previewDescriptors, backward, 2);
            for (const auto& candidates : forward) {
                if (candidates.size() < 2 ||
                    candidates[0].distance >= 0.75f*candidates[1].distance) continue;
                const auto& match = candidates[0];
                const auto& reverse = backward[match.trainIdx];
                if (reverse.size() >= 2 &&
                    reverse[0].distance < 0.75f*reverse[1].distance &&
                    reverse[0].trainIdx == match.queryIdx)
                    matches.push_back(match);
            }
        }
        if (previewGray.empty()) {
            cv::drawKeypoints(gray, keypoints, visualization, cv::Scalar(0,255,0));
        } else {
            cv::drawMatches(previewGray, previewKeypoints, gray, keypoints, matches,
                            visualization, cv::Scalar(0,255,0), cv::Scalar(0,0,255),
                            std::vector<char>(), cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
        }
        cv::putText(visualization,
                    "Descriptor matches: " + std::to_string(matches.size()) +
                    " | current keypoints: " + std::to_string(keypoints.size()),
                    cv::Point(10,25), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                    cv::Scalar(0,255,255), 1, cv::LINE_AA);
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
        double inlier_threshold_mm = 50.0)
    {
        feature_input::validate(frame, depth, latest);
        return get_transformation_matrix(
            frame->getCvFrame(), depth->getFrame(), *latest,
            feature_input::intrinsics(K), camera_from_imu, inlier_threshold_mm);
    }

    // latest.q maps IMU coordinates into its fixed world frame.
    // camera_from_imu maps IMU vectors into camera coordinates.
    // Images must be undistorted/aligned, with K matching their geometry.
    // Returns previous-camera -> current-camera; translation is in mm.
    // First call establishes the reference and returns identi camera_from_imu ty.
    // Failed estimates throw and retain the last successful reference.
    std::pair<Eigen::Matrix4f, Eigen::Vector3f> get_transformation_matrix(
        const cv::Mat& frame,
        const cv::Mat& depth,
        const Pose& latest,
        const Eigen::Matrix3d& K,
        const Eigen::Matrix3d& camera_from_imu,
        double inlier_threshold_mm = 50.0)
    {
        // checks
        if (frame.empty() ||
            (frame.type() != CV_8UC3 && frame.type() != CV_8UC1) ||
            depth.type() != CV_16UC1 || frame.size() != depth.size())
            throw std::invalid_argument("Expected aligned gray/BGR image and uint16 depth in mm");
        if (!K.allFinite() || K(0,0) <= 0 || K(1,1) <= 0 ||
            !K.row(2).isApprox(Eigen::RowVector3d(0,0,1)) ||
            std::abs(K(0,1)) > 1e-9 || std::abs(K(1,0)) > 1e-9)
            throw std::invalid_argument("Expected finite pinhole intrinsics with positive focal lengths");
        if (!latest.q.coeffs().allFinite() || latest.q.norm() < 1e-12 ||
            !camera_from_imu.allFinite() ||
            !(camera_from_imu.transpose()*camera_from_imu).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
            std::abs(camera_from_imu.determinant()-1.0) > 1e-6 ||
            !std::isfinite(inlier_threshold_mm) || inlier_threshold_mm <= 0)
            throw std::invalid_argument("Invalid orientation, camera/IMU rotation, or threshold");
        if (previousPose && (depth.size() != previousDepth.size() ||
            !K.isApprox(previousK) || !camera_from_imu.isApprox(previousCameraFromImu)))
            throw std::invalid_argument("Image geometry/calibration changed; reset the matcher");

        // getting the grey 1 channel image
        cv::Mat gray;
        if (frame.channels() == 3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        else gray = frame;
        // Keep original resolution so feature pixels index the aligned depth.
        // store keypoints as vector, matrix of descriptors.
        std::vector<cv::KeyPoint> keypoints;
        cv::Mat descriptors;
        // detect features with orb
        orb->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);

        // transform matrix intialization
        Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
        // dont run if no features like in 1st frame. throw error if no meaningful features are detected.
        // This ensures the point cloud does not continue to accumelate if we cannot predict motion
        if (previousPose) {
            if (previousDescriptors.empty() || descriptors.rows < 2)
                throw MotionEstimationError("Not enough descriptors to estimate motion");
            const Eigen::Matrix3d rotation =
                camera_from_imu *
                (latest.q.normalized().conjugate() *
                 previousPose->q.normalized()).toRotationMatrix() *
                camera_from_imu.transpose();

            std::vector<std::vector<cv::DMatch>> forward, backward;
            matcher.knnMatch(previousDescriptors, descriptors, forward, 2);
            matcher.knnMatch(descriptors, previousDescriptors, backward, 2);
            std::vector<Eigen::Vector3d> translations;
            for (const auto& candidates : forward) {
                if (candidates.size() < 2 ||
                    candidates[0].distance >= 0.75f*candidates[1].distance) continue;
                const auto& match = candidates[0];
                const auto& reverse = backward[match.trainIdx];
                if (reverse.size() < 2 ||
                    reverse[0].distance >= 0.75f*reverse[1].distance ||
                    reverse[0].trainIdx != match.queryIdx) continue;

                Eigen::Vector3d before, now;
                if (!backProject(previousKeypoints[match.queryIdx].pt, previousDepth, K, before) ||
                    !backProject(keypoints[match.trainIdx].pt, depth, K, now)) continue;
                translations.push_back(now - rotation*before);
            }

            // Fixed-rotation consensus: each match proposes one translation.
            std::vector<std::size_t> best;
            for (const auto& candidate : translations) {
                std::vector<std::size_t> inliers;
                for (std::size_t i = 0; i < translations.size(); ++i)
                    if ((translations[i]-candidate).norm() <= inlier_threshold_mm)
                        inliers.push_back(i);
                if (inliers.size() > best.size()) best = std::move(inliers);
            }
            if (best.size() < 1 || best.size()*2 <= translations.size())
               throw MotionEstimationError("Not enough consistent depth matches to estimate motion");

            Eigen::Vector3d translation = Eigen::Vector3d::Zero();
            for (auto i : best) translation += translations[i];
            translation /= static_cast<double>(best.size());
            transform.block<3,3>(0,0) = rotation.cast<float>();
            transform.block<3,1>(0,3) = translation.cast<float>();
        }
        previousDescriptors = descriptors.clone();
        previousKeypoints = std::move(keypoints);
        previousDepth = depth.clone();
        previousPose = latest;
        previousK = K;
        previousCameraFromImu = camera_from_imu;
        return {transform, Eigen::Vector3f(transform.block<3, 1>(0, 3))};
    }

    void reset() {
        previewGray.release();
        previewDescriptors.release();
        previewKeypoints.clear();
        previousPose.reset();
        previousDepth.release();
        previousDescriptors.release();
        previousKeypoints.clear();
    }

private:
    cv::Mat previewGray, previewDescriptors;
    std::vector<cv::KeyPoint> previewKeypoints;
    cv::Ptr<cv::ORB> orb = cv::ORB::create(1000);
    cv::BFMatcher matcher{cv::NORM_HAMMING, false};
    cv::Mat previousDepth, previousDescriptors;
    std::vector<cv::KeyPoint> previousKeypoints;
    std::optional<Pose> previousPose;
    Eigen::Matrix3d previousK, previousCameraFromImu;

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
    const Eigen::Matrix4f matrix 
)
{
    // creates frame and initalizes it
    FramePointcloud frame;
    // assigns imu pose to FramePointClouds
    frame.imu_pose = imu_pose;
    frame.transformation_matrix = matrix;

    // getting camera intrinsic parameters
    const double fx = K(0, 0);
    const double fy = K(1, 1);
    const double cx = K(0, 2);
    const double cy = K(1, 2);

    // initializing points
    auto& points = frame.untransformed_frame_pointcloud;
    points.resize(6, static_cast<Eigen::Index>(depth.total()));

    Eigen::Index count = 0;
    // iterating through the rows and columns of the image.
    for (int v = 0; v < depth.rows; ++v) {
        for (int u = 0; u < depth.cols; ++u) {
            // get the depth at the x and y of the image
            const uint16_t d = depth.at<uint16_t>(v, u);
            if (d == 0) continue;
            
            // getting the x, y and z in mm from intrinsic parameters.
            const float Z = static_cast<float>(d);
            const float X = static_cast<float>((u - cx) * Z / fx);
            const float Y = static_cast<float>((v - cy) * Z / fy);
            const cv::Vec3b bgr = color.at<cv::Vec3b>(v, u);

            // adding the vector x,y,z,r,g,b to the points matrix.
            points.col(count++) <<
                X, Y, Z,
                static_cast<float>(bgr[2]),
                static_cast<float>(bgr[1]),
                static_cast<float>(bgr[0]);
        }
    }

    // removes unnessesary columns and rows.
    points.conservativeResize(Eigen::NoChange, count);
    return frame;
}

inline Eigen::Matrix<float, 6, Eigen::Dynamic> mergePointClouds(
    const std::vector<FramePointcloud>& frames)
{
    // get number of points in pointcloud
    Eigen::Index total = 0;
    for (const auto& frame : frames)
        total += frame.untransformed_frame_pointcloud.cols();

    // instantiate global pointcloud
    Eigen::Matrix<float, 6, Eigen::Dynamic> global(6, total);

    // 
    Eigen::Index offset = 0;
    for (const auto& frame : frames) {
        // if pointcloud is not empty, then get the world point cloud
        const Eigen::Index count =
            frame.untransformed_frame_pointcloud.cols();

        if (count == 0) continue;

        global.middleCols(offset, count) = frame.worldPointCloud();
        offset += count;
    }

    return global;
}
inline FramePointcloud toFramePointCloud(
    const std::shared_ptr<dai::ImgFrame>& color,
    const std::shared_ptr<dai::ImgFrame>& depth,
    const std::optional<Pose>& imu_pose,
    const std::vector<std::vector<float>>& K,
    const Eigen::Matrix4f matrix)
{
    feature_input::validate(color, depth, imu_pose);
    return toFramePointCloud(color->getCvFrame(), depth->getFrame(),
                             *imu_pose, feature_input::intrinsics(K), matrix);
}
