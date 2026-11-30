#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "depthai/depthai.hpp"
#include <Eigen/Dense>

#include "types.hpp"
#include "imu/imu.hpp"

class SLAM{

public:
    // Constructor
    SLAM();

    // Run loop
    void run();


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

    // GLOBAL VARIABLES ~~~~~~~~~~~~~~~

    // History of pose (global frame)
    std::vector<Pose> pose_history;

    // History of transforms (relative) -- incase we need this
    std::vector<Transform> transformation_history;

    // Current position (global frame)
    Pose current_pose;

    // Previous absolute imu orientation, used to get the relative motion between frames
    std::optional<Pose> prev_imu;


    // IMU NODE ~~~~~~~~~~~~~~~
    // Instance of the IMU Class 
    IMU::ImuBuffer ImuBuffer;   // keeps trakc of rolling buffer of imu readings

    // FEATURE MATCHING NODE  ~~~~~~~~~~~~~~~
    // Instance of FEATURES Class

    // VISUALIZATION NODE  ~~~~~~~~~~~~~~~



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