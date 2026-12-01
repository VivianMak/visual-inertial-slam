#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <iostream>
#include <vector>
#include <array>
#include <cstdint>

struct Point {
    float x;
    float y;
    float d;
    float z;
    int r;
    int g;
    int b;
};

struct Feature {
    std::array<uint8_t, 32> descriptor;
    Point point;
    std::vector<int> matches;
};

// Everything needed to visualize the matches.
struct MatchingResult {
    cv::Mat gray;
    cv::Mat previousGray;

    std::vector<cv::KeyPoint> keypoints;
    std::vector<cv::KeyPoint> previousKeypoints;

    std::vector<cv::DMatch> goodMatches;
};




class feature_detection_and_matching_nodes {
public:
    std::vector<Feature> previous_features;

    cv::Ptr<cv::ORB> orb = cv::ORB::create(1000);
    cv::BFMatcher matcher{cv::NORM_HAMMING, false};
    std::vector<cv::Mat> transformations;
    cv::Mat previousGray;
    cv::Mat previousDescriptors;
    std::vector<cv::KeyPoint> previousKeypoints;

    MatchingResult feature_detection_matching(const cv::Mat& frame, const cv::Mat& depth, const std::optional<Pose> latest) {
        MatchingResult result;
        // Store the previous frame's information for visualization.
        result.previousGray = previousGray;
        result.previousKeypoints = previousKeypoints;

        // Resize while preserving aspect ratio.
        cv::Mat resized;
        const double scale = std::min(1.0, 960.0 / frame.cols);
        cv::resize(frame, resized, cv::Size(), scale, scale);
        cv::cvtColor(resized, result.gray, cv::COLOR_BGR2GRAY);
        cv::Mat descriptors;

        // Detect features and compute descriptors.
        orb->detectAndCompute(
            result.gray,
            cv::noArray(),
            result.keypoints,
            descriptors
        );

        // Match previous features to current features.
        if (!previousDescriptors.empty() && descriptors.rows >= 2) {
            std::vector<std::vector<cv::DMatch>> neighbors;

            matcher.knnMatch(
                previousDescriptors,
                descriptors,
                neighbors,
                2
            );

            // Lowe's ratio test.
            for (const auto& candidates : neighbors) {
                if (candidates.size() < 2)
                    continue;

                if (candidates[0].distance <
                    0.75f * candidates[1].distance) {
                    result.goodMatches.push_back(candidates[0]);
                }
            }
        }

        // Save current frame information for the next iteration.
        previousGray = result.gray;
        previousDescriptors = descriptors;
        translation = translation_matrix
        previousKeypoints = result.keypoints;

        return result;
    }
};
 
FramePointcloud toFramePointCloud(
    const cv::Mat& color,
    const cv::Mat& depth,
    const Pose& imu_pose,
    const Eigen::Matrix3d& K)
{
    // creates frame and initalizes it
    FramePointcloud frame;
    // assigns imu pose to FramePointClouds
    frame.imu_pose = imu_pose;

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