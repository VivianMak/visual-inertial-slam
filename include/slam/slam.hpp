#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "depthai/depthai.hpp"
#include <Eigen/Dense>

#include "types.hpp"
#include "imu/imu.hpp"
#include "features/feature_matching_and_detection.h"

class SLAM{

public:
    // Constructor
    SLAM();

    // Run loop
    void run();

    // Local clouds plus their camera-to-world transforms.
    std::vector<FramePointcloud> pointclouds;
    feature_operations feature_ops;


private:
    // DEVICE INITALIZATION VARIABLES ~~~~~~~~~~~~~~~
    std::shared_ptr<dai::Device> device;
    std::unique_ptr<dai::Pipeline> pipeline;

    // Nodes
    std::shared_ptr<dai::node::Camera> cam;
    std::shared_ptr<dai::node::Camera> mono_left;
    std::shared_ptr<dai::node::Camera> mono_right;
    std::shared_ptr<dai::node::IMU> imu;
    std::shared_ptr<dai::node::StereoDepth> stereo;

    // Camera outputs (owned by the camera nodes)
    dai::Node::Output* cam_out = nullptr;
    dai::Node::Output* mono_left_out = nullptr;
    dai::Node::Output* mono_right_out = nullptr;

    // Output queues
    std::shared_ptr<dai::MessageQueue> cam_queue;
    std::shared_ptr<dai::MessageQueue> mono_left_queue;
    std::shared_ptr<dai::MessageQueue> mono_right_queue;
    std::shared_ptr<dai::MessageQueue> depth_queue;
    std::shared_ptr<dai::MessageQueue> imu_queue;

    Eigen::Matrix3d camera_from_imu = Eigen::Matrix3d::Identity();

    // GLOBAL VARIABLES ~~~~~~~~~~~~~~~

    // History of pose (global frame)
    // deque: push_back never moves existing poses, so the loop detector can keep pointing into it
    std::deque<Pose> pose_history;

    // History of transforms (relative) -- incase we need this
    std::vector<Transform> transformation_history;

    // Current position (global frame)
    Pose current_pose;

    // Previous absolute imu orientation, used to get the relative motion between frames
    std::optional<Pose> prev_pose;


    // IMU NODE ~~~~~~~~~~~~~~~
    // Instance of the IMU Class 
    IMU::ImuBuffer ImuBuffer;   // keeps trakc of rolling buffer of imu readings

    // FEATURE MATCHING NODE  ~~~~~~~~~~~~~~~
    // Instance of FEATURES Class

    // VISUALIZATION NODE  ~~~~~~~~~~~~~~~

    // calibration parameters
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

    // FUNCTIONS BELOW

    // Initalize luxonis nodes
    void init_device();

    // Initalize other nodes
    void init();

    // update pose history (only with imu for now)
    void update_pose_history(const Pose& latest, const Eigen::Vector3d& translation);


    // TEMPORARY: print a transform's time and 4x4 matrix
    static void printMat(const Pose& mat);


}; // class SLAM