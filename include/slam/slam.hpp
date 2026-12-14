#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "depthai/depthai.hpp"
#include <Eigen/Dense>

#include "core/types.hpp"
#include "imu/imu.hpp"
#include "features/feature_matching_and_detection.h"
#include "loop_closure/closure.hpp"

class SLAM{

public:
    // Constructor
    SLAM();

    // Run slam
    void run();

    // Pending raw clouds: at most two; released after each pair is fused.
    std::vector<FramePointcloud> pointclouds;
    feature_operations feature_ops;


private:
    struct ImagePair {
        // Keep SDK-owned image memory alive while the cv::Mat views are in use.
        std::shared_ptr<dai::ImgFrame> color_frame, depth_frame;
        cv::Mat color, depth;
        Eigen::Matrix3d intrinsics;
        double time = 0.0;
        double rgb_depth_delta_ms = 0.0;
        bool aligned = false;
    };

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

    // GLOBAL VARIABLES ~~~~~~~~~~~~~~~

    // History of pose (global frame)
    // deque: push_back never moves existing poses, so the loop detector can keep pointing into it
    std::deque<Pose> pose_history;

    // History of transforms (relative) -- incase we need this
    // T_prev_cur: pose of current camera in previous camera frame, so pose_k = pose_(k-1) * trans_mat
    // T_prev_cur: T_world_cur = T_world_prev * T_prev_cur 
    std::vector<Transform> transformation_history;

    // Current position (global frame)
    Pose current_pose;

    // Previous absolute imu orientation, used to get the relative motion between frames
    std::optional<Pose> prev_pose;


    // IMU NODE ~~~~~~~~~~~~~~~
    // Instance of the IMU Class - keeps track of rolling buffer of imu readings
    IMU::ImuBuffer ImuBuffer;

    // Intance of Loop Closure Class (indexes into pose_history, so it is declared after it)
    LOOP_CLOSURE::LoopDetector LoopDetector{&pose_history};

    // FEATURE MATCHING NODE  ~~~~~~~~~~~~~~~
    // Instance of FEATURES Class

    // VISUALIZATION NODE  ~~~~~~~~~~~~~~~

    // Calibration parameters
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

    // Incremental mapping state; raw frames are released after each pair.
    const PointCloudFusionOptions fusion_options{50.0f,20.0f};
    ConfirmedPointCloudMap global_map{fusion_options};
    Eigen::Matrix4f previous_camera_to_world=Eigen::Matrix4f::Identity();
    Eigen::Index last_pair_points=0, last_frame_points=0;
    std::size_t accepted_frames=0;


    // FUNCTIONS BELOW -------------------------

    // Setup luxonis
    void init_device();

    // Feature Matching
    ImagePair read_image_pair();
    void store_frame(const ImagePair& images, const Eigen::Matrix4f& relative);
    void fuse_cloud_pair();

    // Output
    void print_mapping_status() const;

    // Saved data from each run
    void save_map(const std::string& stamp) const;
    void save_poses(const std::string& stamp) const;

    /// Clear all varaibles
    void reset_tracking();

    // NOT INTEGRATED (IMU)
    void update_pose_history(const Pose& latest, const Eigen::Vector3d& translation);

}; // class SLAM