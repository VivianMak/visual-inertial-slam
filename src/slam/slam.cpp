#include "slam/slam.hpp"
#include "slam/visualizations.hpp"

#include <iostream>
#include <memory>
#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <utility>

namespace {
using Clock=std::chrono::steady_clock;
class ImuCollector {
public:
    ImuCollector(std::shared_ptr<dai::MessageQueue> queue, IMU::ImuBuffer& buffer);
    ~ImuCollector();
    std::optional<Pose> poseForImage(double image_time);
    void report(double image_time, const std::optional<Pose>& pose, std::size_t accepted_frames);
    void stop();
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};


struct ImuCollector::Impl {
    std::shared_ptr<dai::MessageQueue> queue;
    IMU::ImuBuffer& buffer;
    std::atomic<std::size_t> batches{0}, packets{0};
    std::atomic<bool> failed{false};
    Clock::time_point last_status = Clock::now()-std::chrono::seconds(1);
    std::jthread worker;

    Impl(std::shared_ptr<dai::MessageQueue> input, IMU::ImuBuffer& history)
        : queue(std::move(input)), buffer(history) {
        if (!queue) throw std::invalid_argument("IMU queue must be initialized");
        worker = std::jthread([this](std::stop_token stop) {
            try {
                while (!stop.stop_requested()) {
                    const auto data = queue->tryGetAll<dai::IMUData>();
                    batches.fetch_add(data.size());
                    for (const auto& message : data) {
                        if (!message) continue;
                        packets.fetch_add(message->packets.size());
                        buffer.imu2transform(message);
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
            } catch (const std::exception& error) {
                std::cerr << "IMU collector failed: " << error.what() << std::endl;
                failed = true;
            }
        });
    }
};

ImuCollector::ImuCollector(std::shared_ptr<dai::MessageQueue> queue, IMU::ImuBuffer& buffer)
    : impl_(std::make_unique<Impl>(std::move(queue),buffer)) {}
ImuCollector::~ImuCollector() { stop(); }

void ImuCollector::stop() {
    impl_->worker.request_stop();
    if (impl_->worker.joinable()) impl_->worker.join();
}
std::optional<Pose> ImuCollector::poseForImage(double image_time) {
    if (impl_->failed)
        throw std::runtime_error("IMU collector stopped; see the preceding diagnostic");
    auto pose = impl_->buffer.poseAt(image_time);
    const auto deadline = Clock::now()+std::chrono::milliseconds(40);
    while (!pose && Clock::now()<deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        pose = impl_->buffer.poseAt(image_time);
    }
    return pose;
}
void ImuCollector::report(double image_time, const std::optional<Pose>& pose,
                          std::size_t accepted_frames) {
    if (Clock::now()-impl_->last_status < std::chrono::seconds(1)) return;
    std::cout << "Image time=" << image_time
              << " s | IMU batches=" << impl_->batches.load()
              << " packets=" << impl_->packets.load()
              << " | image-time pose=" << (pose ? "interpolated" : "missing");
    if (auto range=impl_->buffer.timeRange())
        std::cout << " | IMU coverage=" << range->first << ".." << range->second << " s";
    std::cout << " | accepted frames=" << accepted_frames << std::endl;
    impl_->last_status = Clock::now();
}


} // namespace

SLAM::SLAM() {}


/* Initialize nodes from camera */
void SLAM::init_device() {

    // Create device and pipeline
    // device = std::make_shared<dai::Device>();  // was not connecting for me so i tried another command. 
    device = std::make_shared<dai::Device>(dai::UsbSpeed::HIGH);
    pipeline = std::make_unique<dai::Pipeline>(device);
    std::cout << "Connected IMU: " << device->getConnectedIMU() << std::endl;

    // CAMERA (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/camera/)
    cam = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    mono_left = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    mono_right = pipeline->create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    cam_out =  cam->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 10, true);
    mono_left_out = mono_left->requestOutput({640, 480}, std::nullopt, dai::ImgResizeMode::CROP, 10);
    mono_right_out = mono_right->requestOutput({640, 480}, std::nullopt, dai::ImgResizeMode::CROP, 10);

    // Apply some manipulation to camera stream
    //  - correct for wide lens distrotion
    //  - correct orientation (flip?)
    //  - correct color channel (rgb)
    // cam_out->setNumFramesPools(2);

    // IMU (https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/imu/)

    imu = pipeline->create<dai::node::IMU>();
    // enable at 100 hz rate
    imu->enableIMUSensor(dai::IMUSensor::ROTATION_VECTOR, 100);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);

    const auto calibration = device->readCalibration();
    const auto extrinsics =
        calibration.getImuToCameraExtrinsics(dai::CameraBoardSocket::CAM_A);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            camera_from_imu(r, c) = extrinsics.at(r).at(c);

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
    // Mono streams feed StereoDepth on-device; do not also transfer them over USB.
    depth_queue = stereo->depth.createOutputQueue(2, false);
    // A collector drains this independently of rendering and map copies.
    imu_queue = imu->out.createOutputQueue(1000, false);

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


SLAM::ImagePair SLAM::read_image_pair() {
    if (!cam_queue || !depth_queue)
        throw std::invalid_argument("Image queues must be initialized");
    ImagePair images;
    images.color_frame = cam_queue->get<dai::ImgFrame>();
    images.depth_frame = depth_queue->get<dai::ImgFrame>();

    // Host queues can drop different frames. Advance the older stream.
    for (int attempt=0; attempt<=8; ++attempt) {
        images.rgb_depth_delta_ms = std::chrono::duration<double,std::milli>(
            images.color_frame->getTimestampDevice() -
            images.depth_frame->getTimestampDevice()).count();
        if (std::abs(images.rgb_depth_delta_ms) <= 20.0) {
            images.aligned = true;
            break;
        }
        if (attempt == 8) break;
        if (images.rgb_depth_delta_ms < 0)
            images.color_frame = cam_queue->get<dai::ImgFrame>();
        else images.depth_frame = depth_queue->get<dai::ImgFrame>();
    }
    images.depth = images.depth_frame->getFrame();
    if (images.depth.empty() || images.depth.type() != CV_16UC1)
        throw std::runtime_error("Expected nonempty uint16 depth frame");
    images.color = images.color_frame->getCvFrame();
    images.time = std::chrono::duration<double>(
        images.color_frame->getTimestampDevice().time_since_epoch()).count();
    const auto metadata = images.color_frame->getTransformation().getIntrinsicMatrix();
    for (int r=0; r<3; ++r)
        for (int c=0; c<3; ++c)
            images.intrinsics(r,c) = metadata[r][c];
    if (!images.intrinsics.allFinite() ||
        images.intrinsics(0,0)<=0 || images.intrinsics(1,1)<=0)
        throw std::runtime_error("RGB frame has invalid camera intrinsics");
    return images;
}


void SLAM::reset_tracking() {
    ImuBuffer.clear();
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

void SLAM::store_frame(const ImagePair& images, const Pose& pose,
                       const Eigen::Matrix4f& relative_matrix) {
    Eigen::Isometry3f previous_to_current=Eigen::Isometry3f::Identity();
    previous_to_current.matrix()=relative_matrix;
    FramePointcloud frame=toFramePointCloud(
        images.color,images.depth,pose,images.intrinsics,Eigen::Matrix4f::Identity());
    frame.transformation_matrix=
        previous_camera_to_world*previous_to_current.inverse().matrix();
    previous_camera_to_world=frame.transformation_matrix;
    last_frame_points=frame.untransformed_frame_pointcloud.cols();
    pointclouds.push_back(std::move(frame));
    ++accepted_frames;

    Eigen::Isometry3d camera_to_world=Eigen::Isometry3d::Identity();
    camera_to_world.matrix()=previous_camera_to_world.cast<double>();
    current_pose=Pose::fromIsometry(pose.time,camera_to_world);
    pose_history.push_back(current_pose);
    Transform relative{.time=pose.time};
    relative.trans_mat.matrix()=relative_matrix.cast<double>();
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

/* Run loop */
void SLAM::run() {
    // // Initialize other nodes - would need to declare another variable, so maybe not
    // SLAM::init();
    // Initalize and start pipeline
    init_device();
    Visualizations view;
    reset_tracking();
    pipeline->start();
    ImuCollector imu_collector(imu_queue,ImuBuffer);

    while (pipeline->isRunning()) {
        if (!view.renderOnce()) break;
         // Read info from the node
        const auto images=read_image_pair();
        if (!view.showDepth(images.depth,images.rgb_depth_delta_ms)) break;

        // Get ORIENTATION via imu 
        const auto pose=imu_collector.poseForImage(images.time);
        imu_collector.report(images.time,pose,accepted_frames);
        if (!pose || !images.aligned) {
            view.showWaiting(images.color,!pose);
            continue;
        }

        Eigen::Matrix4f relative;
        try {
            const auto motion=feature_ops.get_transformation_matrix(
                images.color,images.depth,*pose,images.intrinsics,camera_from_imu);
            relative=motion.first;
            std::cout << "Translation previous->current (mm): ["
                      << motion.second.transpose() << "]\n";
        } catch (const MotionEstimationError& error) {
            std::cerr << "Skipping frame: " << error.what() << '\n';
            view.showMotion(feature_ops);
            continue;
        }

        view.showMotion(feature_ops);
        store_frame(images,*pose,relative);
        view.appendPose(current_pose);
        printMat(current_pose);
        std::cout << "Length of poses are: " << pose_history.size() << '\n';

        fuse_cloud_pair();
        print_mapping_status();
        view.showMap(global_map.points());
        if (!view.renderOnce()) break;
        // TODO: exit if we detect loop closure.
    }

    imu_collector.stop();
    pipeline->stop();
    pipeline->wait();
    std::cout << "Closed connection to luxonois device.\n";
}
