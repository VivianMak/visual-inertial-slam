#include <iostream>
#include <memory>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"
#include "slam/slam.hpp"
#include "imu/imu.hpp"
#include "CloudPeek/PointCloudViewer.hpp"

#include "features/feature_matching_and_detection.h"
SLAM::SLAM() {}


/* Initialize nodes from camera */
void SLAM::init_device() {

    // Create device and pipeline
    // device = std::make_shared<dai::Device>();  // was not connecting for me so i tried another command. 
    device = std::make_shared<dai::Device>(dai::UsbSpeed::HIGH);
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
    if(!prev_pose) prev_pose = imu_now;

    // Relative motion since the last frame: T_delta = T_prev^-1 * T_now
    Transform delta { .time = imu_now.time };
    delta.trans_mat = prev_pose->toIsometry().inverse() * imu_now.toIsometry();
    prev_pose = imu_now;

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
    std::cout << "t = " << mat.time << " s\n";

    // print full 4x4, fixed width so columns line up
    const Eigen::Matrix4d m = mat.toIsometry().matrix();
    for (int r = 0; r < 4; ++r) {
        std::cout << "  [" << m.row(r) << "]\n";
    }
}


/* Run loop */
void SLAM::run() {

    // // Initialize other nodes - would need to declare another variable, so maybe not
    // SLAM::init();

    // Initalize and start pipeline
    SLAM::init_device();
    PointCloudViewer viewer(1280, 720, "World Point Cloud");
    cv::namedWindow("Feature Matches", cv::WINDOW_NORMAL);
    cv::resizeWindow("Feature Matches", 1280, 480);
    pipeline->start();

    while(pipeline->isRunning()){
        if (!viewer.renderOnce()) break;

        // Read info from the node
        auto cam_frame = cam_queue->get<dai::ImgFrame>();
        auto depth_frame = depth_queue->get<dai::ImgFrame>();
        const cv::Mat match_view =
            feature_ops.drawFeatureMatches(cam_frame->getCvFrame());
        cv::imshow("Feature Matches", match_view);
        const int key = cv::waitKey(1);
        if (key == 27 || cv::getWindowProperty(
                "Feature Matches", cv::WND_PROP_VISIBLE) < 1) break;


        // Get ORIENTATION via imu 
        std::optional<Pose> latest;
        for(const std::shared_ptr<dai::IMUData>& imu_data : imu_queue->tryGetAll<dai::IMUData>()) {
            // convert the imu into a 4x4 transformation matrix directly
            latest = ImuBuffer.imu2transform(imu_data);
        }

        // for converting pixel space to real space in mm
        auto calibration = device->readCalibration();
        auto K = calibration.getCameraIntrinsics(
            dai::CameraBoardSocket::CAM_A, 640, 480
        );

        // for getting camera direction from IMU.
        const auto extrinsics = calibration.getImuToCameraExtrinsics(dai::CameraBoardSocket::CAM_A);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                camera_from_imu(r, c) = extrinsics.at(r).at(c);

        double fx = K[0][0];
        double fy = K[1][1];
        double cx = K[0][2];
        double cy = K[1][2];

        // Skip on first iteration when no features matched


        // DEBUGGGING THE IMU NODE ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~```
        // print the current pose and time (right now should just be deriving rotation)
        SLAM::printMat(current_pose);
        // print the length of pose history
        std::cout << "Length of poses are: " << pose_history.size() << '\n';

        // CALL FEATURE DETCTION 
        if (!latest) continue;
        // define transformation matrix which is the rotation matrix x the transaltion matrix
        Eigen::Matrix4f transformation_matrix;
        Eigen::Vector3f translation;
        // get the matrix using feature detection and the imu. If it is unable to estimate the matrix the function 
        // outputs a error which is caught and the frame is skipped.
        try {
            auto motion = feature_ops.get_transformation_matrix(
                cam_frame, depth_frame, latest, K, camera_from_imu);
            transformation_matrix = motion.first;
            translation = motion.second;
        } catch (const MotionEstimationError& error) {
            std::cerr << "Skipping frame: " << error.what() << '\n';
            continue;
        }
        // adds the pointcloud to a array of pointclouds
        pointclouds.push_back(toFramePointCloud(cam_frame,depth_frame,latest,K, transformation_matrix));
        

        // Update current pose and the pose / transform histories
        update_pose_history(*latest, translation.cast<double>());

        // PLOT IN VISUALIZER
        // calls a function to merge all the pointclouds into a big pointcloud.
        Eigen::Matrix<float, 6, Eigen::Dynamic> world = mergePointClouds(pointclouds);
        // print log
        std::cout << "Frame points: "
                  << pointclouds.back().untransformed_frame_pointcloud.cols()
                  << " | World points: " << world.cols() << '\n';

        // display the points. 
        std::vector<Point> displayPoints;
        displayPoints.reserve(world.cols());

        for (Eigen::Index i = 0; i < world.cols(); ++i) {
            displayPoints.push_back({
                // Display-only +90 degree Y rotation: (x, y, z) -> (z, y, -x).
                world(2, i) * 0.001f,
                world(1, i) * 0.001f,
                -world(0, i) * 0.001f,
                static_cast<uint8_t>(world(3, i)),
                static_cast<uint8_t>(world(4, i)),
                static_cast<uint8_t>(world(5, i))
            });
        }

        viewer.setPoints(displayPoints); // Replaces the old cloud.
        if (!viewer.renderOnce()) break;
        // Exit condition
        // temp exit condition after 100 frames
        if (pointclouds.size() > 100) {
            break;
        }
        // TODO: exit if we detect loop closure
    }

    // Close connection to the device
    pipeline->stop();
    pipeline->wait();
    cv::destroyWindow("Feature Matches");
    std::cout << "Closed connection to luxonois device.\n";
}