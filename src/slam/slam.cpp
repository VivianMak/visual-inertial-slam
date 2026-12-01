#include <iostream>
#include <memory>
#include <opencv2/opencv.hpp>
#include <optional>
#include <print>
#include <string>
#include <vector>
#include <print>

#include "depthai/depthai.hpp"
#include "slam/slam.hpp"
#include "imu/imu.hpp"
#include "CloudPeek/PointCloudViewer.hpp"

// #include "features/feature_matching_and_detection.h"


SLAM::SLAM() {
private:
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

public:
    std::vector<FramePointcloud> pointclouds;
}


/* Initialize nodes from camera */
void SLAM::init_device() {

    // Create device and pipeline
    device = std::make_shared<dai::Device>();
    pipeline = std::make_unique<dai::Pipeline>(device);

    // CAMERA (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/camera/)
    cam = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    mono_left = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    mono_right = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    cam_out =  cam->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30);
    mono_left_out = mono_left->requestOutput({640, 480});
    mono_right_out = mono_right->requestOutput({640, 480});

    // Apply some manipulation to camera stream
    //  - correct for wide lens distrotion
    //  - correct orientation (flip?)
    //  - correct color channel (rgb)
    // cam_out->setNumFramesPools(2);

    // IMU (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/imu/)

    imu = pipeline->create<dai::node::IMU>();
    // enable at 100 hz rate
    imu->enableIMUSensor({dai::IMUSensor::ROTATION_VECTOR, dai::IMUSensor::ACCELEROMETER_CALIBRATED, dai::IMUSensor::GYROSCOPE_CALIBRATED}, 100);
    imu->setBatchReportThreshold(1);

    // camera calibtation get the camera
    device = std::make_shared<dai::Device>();
    auto calibration = device->readCalibration();
    auto K = calibration.getCameraIntrinsics(
        dai::CameraBoardSocket::CAM_A, 640, 480
    );

    fx = K[0][0];
    fy = K[1][1];
    cx = K[0][2];
    cy = K[1][2];

    // STEREO DEPTH (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/stereo_depth)
    stereo = pipeline->create<dai::node::StereoDepth>()->build(
        *mono_left_out, *mono_right_out, dai::node::StereoDepth::PresetMode::ROBOTICS);
    
    // apply some configurations for stereo to impove accuracy
    stereo->setLeftRightCheck(true);    // Better handling for occlusions:
    stereo->setSubpixel(true);          // Better accuracy for longer distance:
    stereo->setDepthAlign(dai::CameraBoardSocket::CAM_A);  // depth pixels line up with rgb
    stereo->setOutputSize(640, 480); // match outputsize


    // Define output queues to read from
    cam_queue = cam_out->createOutputQueue(2, false);
    mono_left_queue  = mono_left_out->createOutputQueue(2, false);
    mono_right_queue = mono_right_out->createOutputQueue(2, false);
    depth_queue = stereo->depth.createOutputQueue(2, false);
    // ~100 imu msgs/s; 50 gives ~0.5 s of slack if the loop stalls, non-blocking drops oldest when full
    imu_queue = imu->out.createOutputQueue(50, false);

}

/**
 * Initalize other classes of the pipeline
 */
void SLAM::init(){
    // Nothing yet -- ImuBuffer is a member now
}

/**
 * update pose history
 */
void SLAM::update_pose_history(const Pose& latest, const Eigen::Vector3d& translation){

    // Absolute orientation of the imu in its world frame
    Pose imu_now = latest;

    // First reading: nothing to compare against, so delta is identity and the pose starts at identity
    if(!prev_imu) prev_imu = imu_now;

    // Relative motion since the last frame: T_delta = T_prev^-1 * T_now
    Transform delta { .time = imu_now.time };
    delta.trans_mat = prev_imu->toIsometry().inverse() * imu_now.toIsometry();
    prev_imu = imu_now;

    // store this in case
    transformation_history.push_back(delta);

    // Update the current pose in the global frame by multiplying the relative transition matrix
    // (fromIsometry re-normalizes the rotation so it doesn't drift)
    current_pose = Pose::fromIsometry(delta.time, current_pose.toIsometry() * delta.trans_mat);

    pose_history.push_back(current_pose);
}

/**
 * TEMPOROARY
 */
void SLAM::printMat(const Pose& mat) {

    // print time
    std::println("t = {:.3f} s", mat.time);

    // print full 4x4, fixed width so columns line up
    const Eigen::Matrix4d m = mat.toIsometry().matrix();
    for (int r = 0; r < 4; ++r) {
        std::println("  [{:8.4f} {:8.4f} {:8.4f} {:8.4f}]", m(r, 0), m(r, 1), m(r, 2), m(r, 3));
    }
}


/* Run loop */
void SLAM::run() {

    // // Initialize other nodes - would need to declare another variable, so maybe not
    // SLAM::init();

    // Initalize and start pipeline
    SLAM::init_device();
    pipeline->start();

    while(pipeline->isRunning()){

        // Read info from the node
        auto cam_frame = cam_queue->get<dai::ImgFrame>();
        auto depth_frame = depth_queue->get<dai::ImgFrame>();

        // Get ORIENTATION via imu 
        std::optional<Pose> latest;
        for(const std::shared_ptr<dai::IMUData>& imu_data : imu_queue->tryGetAll<dai::IMUData>()) {
            // convert the imu into a 4x4 transformation matrix directly
            latest = ImuBuffer.imu2transform(imu_data);
        }

        auto calibration = device->readCalibration();
        auto K = calibration.getCameraIntrinsics(
            dai::CameraBoardSocket::CAM_A, 640, 480
        );

        double fx = K[0][0];
        double fy = K[1][1];
        double cx = K[0][2];
        double cy = K[1][2];

        // Get TRANSLATION via feature detection
        std::optional<Eigen::Vector3d> translation;
        feature_matching = feature_detection_and_matching_nodes(cam_frame, depth_frame, latest)
        
        // Skip on first iteration when no features matched
        if(!latest || !translation) continue;

        // Update current pose and the pose / transform histories
        update_pose_history(*latest, *translation);


        // DEBUGGGING THE IMU NODE ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~``
        // print the current pose and time (right now should just be deriving rotation)
        SLAM::printMat(current_pose);
        // print the length of pose history
        std::println("Length of poses are: {}\n", pose_history.size());


        // CALL FEATURE DETCTION 

        // TODO: frame_points doesn't exist yet
        // if (frame_points.size() > 1){
        //     // FEATURE MATCHING
        //     feature_detection_and_matching_nodes();
        // }

        // PLOT IN VISUALIZER

        // Exit condition
        // TODO: exit if we detect loop closure
    }

    // Close connection to the device
    pipeline->stop();
    pipeline->wait();
    std::println("Closed connection to luxonois device.");
}