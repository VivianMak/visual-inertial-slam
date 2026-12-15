#include "slam/slam.hpp"
#include "slam/visualizations.hpp"
#include "core/helpers.hpp"
#include "core/params.hpp"
#include "core/pcd.hpp"
#include "loop_closure/closure.hpp"
#include "benchmark/ground_truth.hpp"

#include <iostream>
#include <print>
#include <memory>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>


// First Ctrl+C ends the run cleanly (so the map can still be saved); a second one kills the program.
static std::atomic<bool> stop_requested = false;
static void requestStop(int) {
    stop_requested = true;
    std::signal(SIGINT, SIG_DFL);
}

// MMDD_HHMMSS for the current local time, shared by every file a run saves
static std::string runStamp() {
    const std::time_t now = std::time(nullptr);
    std::ostringstream stamp;
    stamp << std::put_time(std::localtime(&now), "%m%d_%H%M%S");
    return stamp.str();
}


SLAM::SLAM() {}

/* Initialize nodes from camera */
void SLAM::init_device() {
    // TODO: Manipulation nodes to camera streams and depth streams

    // Create device and pipeline
    device = std::make_shared<dai::Device>(dai::UsbSpeed::HIGH);
    pipeline = std::make_unique<dai::Pipeline>(device);

    // RGB / MONO CAMERA (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/camera/)
    cam = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    mono_left = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    mono_right = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    cam_out =  cam->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 10, true);
    mono_left_out = mono_left->requestOutput({640, 480}, std::nullopt, dai::ImgResizeMode::CROP, 10);
    mono_right_out = mono_right->requestOutput({640, 480}, std::nullopt, dai::ImgResizeMode::CROP, 10);

    // IMU (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/imu/)
    imu = pipeline->create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ROTATION_VECTOR, 100);     // enable at 100 hz rate
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    // CALIBRATION
    const auto calibration = device->readCalibration();

    // STEREO DEPTH (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/stereo_depth)
    stereo = pipeline->create<dai::node::StereoDepth>()->build(
        *mono_left_out, *mono_right_out, dai::node::StereoDepth::PresetMode::ROBOTICS);
    
    // apply some configurations for stereo to impove accuracy
    stereo->setLeftRightCheck(true);    // Better handling for occlusions:
    stereo->setSubpixel(true);          // Better accuracy for longer distance:
    cam_out->link(stereo->inputAlignTo); // Align to this exact undistorted RGB crop.
    stereo->setOutputSize(640, 480); // match outputsize


    // Define output queues to read from
    cam_queue = cam_out->createOutputQueue(2, false);
    depth_queue = stereo->depth.createOutputQueue(2, false);
    imu_queue = imu->out.createOutputQueue(1000, false);

}

/* Run loop */
void SLAM::run() {

    // Set up visualizations
    Visualizations view(VISUALIZATIONS);
    reset_tracking();

    // Ctrl+C stops the loop; without the pop-up windows it is the only way to end a run.
    stop_requested = false;
    std::signal(SIGINT, requestStop);

    // Initalize and start pipeline
    init_device();
    pipeline->start();
    GroundTruthLogger truth(RECORD_GROUND_TRUTH, GROUND_TRUTH_STEP_MM);   // Enter = one real step, for benchmarking translation

    // while camera is running and returning data. 
    while (pipeline->isRunning() && !stop_requested) 
    {
        if (!view.renderOnce()) break;
         // Read info from the node
        const auto images=read_image_pair();
        // view.showDepth is in visualizations and it shows the depth. 
        // If it is unable to open a window it is false and the program ends. 
        if (!view.showDepth(images.depth,images.rgb_depth_delta_ms)) break;

        // RGB and depth must still come from the same capture time. images.aligned is a bool calculated in
        // read_image_pair that is true when the color image and depth image are captures within 20ms of each other. 
        if (!images.aligned) {
            // show on diagnostic histogram and image feature visualizations that it is waiting for aligned images.
            view.showWaiting(images.color,false);
            continue;
        }
        // get the transformation matrix that shows how the camera moves from the previous frame to the current frame. 
        Eigen::Matrix4f relative;
        try {
            const auto motion=feature_ops.get_transformation_matrix(
                images.color,images.depth,images.time,images.intrinsics);
            relative=motion.first;
            std::cout << "Translation previous->current (mm): ["
                      << motion.second.transpose() << "]\n";
        } catch (const MotionEstimationError& error) {
            std::cerr << "Skipping frame: " << error.what() << '\n';
            view.showMotion(feature_ops);

            if (accepted_frames <= 1)
                reset_tracking();

            continue;
        }

        view.showMotion(feature_ops);
        store_frame(images,relative);
        truth.setLatest(pose_history.size() - 1, current_pose.time);
        view.appendPose(current_pose);

        // Print to terminal
        std::println("\n[APPEND POSE] Added new pose in global frame to history. (Length: {})", pose_history.size());
        printMat(current_pose);

        fuse_cloud_pair();
        print_mapping_status();
        view.showMap(global_map.points());
        if (!view.renderOnce()) break;

        // // Check for loop closure
        // if(LoopDetector.detected_loop_closure()){
        //     std::println("LOOP IS CLOSED, exiting program.");
        //     break;
        // }
    }

    // End device pipeline
    std::signal(SIGINT, SIG_DFL);
    pipeline->stop();
    pipeline->wait();
    std::cout << "Closed connection to luxonois device.\n";

    // Saving poses and point cloud for post-run debugging - toggleable in params
    const std::string stamp = runStamp();
    if (SAVE_PCD) save_map(stamp);
    if (SAVE_POSES) save_poses(stamp);
    truth.save(std::filesystem::path(PROJECT_ROOT) / "data" / "poses" / (stamp + "_truth.csv"));
}


/**
 * PER-LOOP MAPPING
 */

SLAM::ImagePair SLAM::read_image_pair() {
    // if there was not any cam_queue and depth_queue initiated in init_device
    if (!cam_queue || !depth_queue)
        throw std::invalid_argument("Image queues must be initialized");
    // defines the 2 images in a imagepair. a imagepair consists of color and depth image
    ImagePair images;
    images.color_frame = cam_queue->get<dai::ImgFrame>();
    images.depth_frame = depth_queue->get<dai::ImgFrame>();

    // Host queues can drop different frames. Advance the older stream. 
    for (int attempt=0; attempt<=8; ++attempt) {
        // gets the current time and saves it in the imagepair
        images.rgb_depth_delta_ms = std::chrono::duration<double,std::milli>(
            images.color_frame->getTimestampDevice() -
            images.depth_frame->getTimestampDevice()).count();
        // gets the difference between when both images were taken
        // if this difference is less than 20ms it will count it as aligned
        if (std::abs(images.rgb_depth_delta_ms) <= 20.0) {
            images.aligned = true;
            break;
        }
        // tries 8 attempts to get aligned images. 
        if (attempt == 8) break;
        // checks which image is outdated and gets a new image to replace it. 
        // if cam_queue image is out of date it gets the next one. 
        // if depth_queue frame is out of date it gets the next one for that queue
        if (images.rgb_depth_delta_ms < 0)
            images.color_frame = cam_queue->get<dai::ImgFrame>();
        else images.depth_frame = depth_queue->get<dai::ImgFrame>();
    }
    // check that the depth image is not empty(i.e all 0s) or if its not in the correct format. unsigned 16 bit int
    // this would throw a runtime error if depth could not be estimated for the image.
    images.depth = images.depth_frame->getFrame();
    if (images.depth.empty() || images.depth.type() != CV_16UC1)
        throw std::runtime_error("Expected nonempty uint16 depth frame");
    images.color = images.color_frame->getCvFrame();
    images.time = std::chrono::duration<double>(
        images.color_frame->getTimestampDevice().time_since_epoch()).count();
    // get the intrinsic matrix from the metadata.
    const auto metadata = images.color_frame->getTransformation().getIntrinsicMatrix();
    // copies intrinsic data into eigan matrix. 
    for (int r=0; r<3; ++r)
        for (int c=0; c<3; ++c)
            images.intrinsics(r,c) = metadata[r][c];
    // checks if intrinsics are all finite and there is no division by 0 errors
    if (!images.intrinsics.allFinite() ||
        images.intrinsics(0,0)<=0 || images.intrinsics(1,1)<=0)
        throw std::runtime_error("RGB frame has invalid camera intrinsics");
    return images;
}

void SLAM::store_frame(const ImagePair& images, const Eigen::Matrix4f& relative_matrix) {
    Eigen::Isometry3f previous_to_current=Eigen::Isometry3f::Identity();
    previous_to_current.matrix()=relative_matrix;
    FramePointcloud frame=toFramePointCloud(
        images.color,images.depth,images.time,images.intrinsics,Eigen::Matrix4f::Identity());
    frame.transformation_matrix=
        previous_camera_to_world*previous_to_current.inverse().matrix();
    previous_camera_to_world=frame.transformation_matrix;
    last_frame_points=frame.untransformed_frame_pointcloud.cols();
    pointclouds.push_back(std::move(frame));
    ++accepted_frames;

    Eigen::Isometry3d camera_to_world=Eigen::Isometry3d::Identity();
    camera_to_world.matrix()=previous_camera_to_world.cast<double>();
    current_pose=Pose::fromIsometry(images.time,camera_to_world);
    pose_history.push_back(current_pose);
    // Store T_prev_cur (inverse of PnP's T_cur_prev) so pose_k = pose_(k-1) * trans_mat
    Transform relative{.time=images.time};
    relative.trans_mat=previous_to_current.inverse().cast<double>();
    transformation_history.push_back(relative);
}

void SLAM::fuse_cloud_pair() {
    if (pointclouds.size()!=2) return;
    const auto pair=mergePointClouds(pointclouds[0],pointclouds[1],fusion_options);
    last_pair_points=pair.cols();
    global_map.mergeConfirmed(pair);
    pointclouds.clear();
}

void SLAM::print_mapping_status() const {
    std::cout << "Frame points: " << last_frame_points
              << " | Confirmed pair points: " << last_pair_points
              << " | Updated map samples: " << global_map.lastMatchedCount()
              << " | Added map samples: " << global_map.lastAddedCount()
              << " | Pending raw frames: " << pointclouds.size()
              << " | World points: " << global_map.points().cols() << '\n';
}

/* Destructor*/
void SLAM::reset_tracking() {
    ImuBuffer.clear();
    LoopDetector.clear();
    feature_ops.reset();
    pointclouds.clear();
    pose_history.clear();
    transformation_history.clear();
    current_pose=Pose{};
    global_map.clear();
    last_pair_points=0;
    last_frame_points=0;
    accepted_frames=0;
    previous_camera_to_world=Eigen::Matrix4f::Identity();
}



/**
 * HELPER FUNCTIONS
 */

/* Save the fused map to data/maps/MMDD_HHMMSS.pcd and the camera path to MMDD_HHMMSS_trajectory.pcd */
void SLAM::save_map(const std::string& stamp) const {
    if (global_map.points().cols() == 0) {
        std::cout << "Map is empty; nothing to save.\n";
        return;
    }

    const auto dir = std::filesystem::path(PROJECT_ROOT) / "data" / "maps";
    const auto map_path = dir / (stamp + ".pcd");
    const auto trajectory_path = dir / (stamp + "_trajectory.pcd");

    if (savePCD(map_path, global_map.points()))
        std::cout << "Saved " << global_map.points().cols() << " map points to " << map_path << '\n';
    else
        std::cerr << "Failed to save map to " << map_path << '\n';

    // Camera path in the same [X,Y,Z,R,G,B] layout, colored like the live path (cyan)
    Eigen::Matrix<float, 6, Eigen::Dynamic> path(6, pose_history.size());
    for (std::size_t i = 0; i < pose_history.size(); ++i)
        path.col(i) << pose_history[i].t.cast<float>(), 0.0f, 220.0f, 255.0f;
    if (path.cols() > 0 && !savePCD(trajectory_path, path))
        std::cerr << "Failed to save camera path to " << trajectory_path << '\n';
}

/* Save pose_history to data/poses/MMDD_HHMMSS.csv, e.g. to replay a run into the loop closure detector */
void SLAM::save_poses(const std::string& stamp) const {
    if (pose_history.empty()) {
        std::cout << "No poses; nothing to save.\n";
        return;
    }

    const auto path = std::filesystem::path(PROJECT_ROOT) / "data" / "poses" / (stamp + ".csv");
    if (savePoses(path, pose_history))
        std::cout << "Saved " << pose_history.size() << " poses to " << path << '\n';
    else
        std::cerr << "Failed to save poses to " << path << '\n';
}

/**
 * NOT INTEGRATED (IMU)
 * - update pose history w/ IMU rotation
 * - don't delete yet, dependencies of imu tests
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
