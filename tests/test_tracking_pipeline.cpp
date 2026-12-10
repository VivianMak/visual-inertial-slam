#include "features/feature_matching_and_detection.h"
#include "imu/imu.hpp"
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

static void check(bool condition, const char* description) {
    if (!condition) {
        std::cerr << "FAILED: " << description << '\n';
        std::exit(1);
    }
}

static std::shared_ptr<dai::IMUData> report(double time, Eigen::Quaterniond q) {
    auto message = std::make_shared<dai::IMUData>();
    dai::IMUPacket packet;
    auto seconds = static_cast<int64_t>(std::floor(time));
    auto nanos = static_cast<int64_t>(std::llround((time-seconds)*1e9));
    packet.rotationVector.tsDevice = dai::Timestamp{seconds, nanos};
    packet.rotationVector.real = q.w();
    packet.rotationVector.i = q.x();
    packet.rotationVector.j = q.y();
    packet.rotationVector.k = q.z();
    message->packets.push_back(packet);
    return message;
}

int main() {
    constexpr double pi = 3.14159265358979323846;
    const auto identity = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond quarterTurn(Eigen::AngleAxisd(pi/2, Eigen::Vector3d::UnitZ()));

    IMU::ImuBuffer buffer;
    buffer.imu2transform(report(1.0, identity));
    buffer.imu2transform(report(1.02, quarterTurn));
    auto midpoint = buffer.poseAt(1.01);
    const Eigen::Quaterniond expected(Eigen::AngleAxisd(pi/4, Eigen::Vector3d::UnitZ()));
    check(midpoint && midpoint->q.angularDistance(expected) < 1e-6,
          "SLERP at image capture time");
    check(!buffer.poseAt(0.99) && !buffer.poseAt(1.03), "no extrapolation");
    check(buffer.poseAt(1.02).has_value(), "exact report time");
    buffer.imu2transform(report(1.2, identity));
    check(!buffer.poseAt(1.1), "reject a large gap");
    // Retain more than the 20 samples in the legacy raw buffer.
    for (int i=0; i<100; ++i) buffer.imu2transform(report(2+i*0.01, identity));
    check(buffer.poseAt(1.01).has_value(), "retain history for delayed image processing");
    buffer.imu2transform(report(1.005, identity));
    check(buffer.poseAt(1.01)->q.angularDistance(expected)<1e-6, "out-of-order report ignored by interpolation");
    buffer.clear();
    check(!buffer.poseAt(1.01) && !buffer.timeRange(), "reset clears coverage");
    buffer.imu2transform(report(1.0, identity));
    Eigen::Quaterniond negative = quarterTurn;
    negative.coeffs() *= -1;
    buffer.imu2transform(report(1.02, negative));
    check(buffer.poseAt(1.01)->q.angularDistance(expected)<1e-6, "quaternion sign continuity");
    buffer.clear();
    buffer.imu2transform(report(1, Eigen::Quaterniond(0,0,0,0)));
    check(!buffer.timeRange(), "invalid orientation does not enter history");

    IMU::ImuBuffer concurrent;
    std::atomic<bool> finished{false};
    std::thread producer([&] {
        for (int i=0; i<400; ++i) concurrent.imu2transform(report(10+i*0.01, identity));
        finished=true;
    });
    while (!finished) {
        concurrent.poseAt(10.1);
        concurrent.timeRange();
    }
    producer.join();
    check(concurrent.poseAt(12.01).has_value(), "concurrent collection and lookup");

    // Simulate processing an old image while newer IMU reports already exist.
    IMU::ImuBuffer delayed;
    delayed.imu2transform(report(1.0, identity));
    delayed.imu2transform(report(1.02, identity));
    delayed.imu2transform(report(1.5, quarterTurn));
    const auto imagePose = delayed.poseAt(1.01);
    check(imagePose && imagePose->q.angularDistance(identity)<1e-6,
          "old image must not use newest orientation");
    cv::Mat image(240,320,CV_8UC1);
    cv::RNG noise(42);
    noise.fill(image,cv::RNG::UNIFORM,0,256);
    cv::Mat depth(image.size(),CV_16UC1,cv::Scalar(2000));
    Eigen::Matrix3d K; K << 500,0,160,0,500,120,0,0,1;
    feature_operations tracker;
    tracker.get_transformation_matrix(image,depth,1.0,K);
    check(tracker.motionVisualization().cols==image.cols,"first reference preview");
    auto motion=tracker.get_transformation_matrix(image,depth,imagePose->time,K);
    // Float 3D backprojection produces sub-micrometre numerical PnP translation.
    check(motion.first.isApprox(Eigen::Matrix4f::Identity(),1e-3),
          "stationary scene remains stationary despite delayed processing");
    check(tracker.motionVisualization().cols==image.cols*2,"actual reference/current preview");
    cv::Mat blank(image.size(),CV_8UC1,cv::Scalar(0));
    bool rejected=false;
    try { tracker.get_transformation_matrix(blank,depth,imagePose->time,K); }
    catch (const MotionEstimationError&) { rejected=true; }
    check(rejected,"blank frame rejected without moving the reference");
    check(tracker.get_transformation_matrix(image,depth,imagePose->time,K).first.isApprox(motion.first,1e-5),
          "tracking recovers against retained reference");

    // Non-planar scene with known previous->current motion and bad feature matches.
    std::vector<cv::Point3f> scene;
    for (int i=0; i<100; ++i)
        scene.emplace_back((i%10-4.5f)*100.0f,(i/10-4.5f)*80.0f,
                           1500.0f+(i%7)*150.0f);
    cv::Mat camera=(cv::Mat_<double>(3,3)<<500,0,160,0,500,120,0,0,1);
    cv::Mat rvec=(cv::Mat_<double>(3,1)<<0.03,-0.08,0.02);
    cv::Mat tvec=(cv::Mat_<double>(3,1)<<120,-35,60);
    std::vector<cv::Point2f> pixels;
    cv::projectPoints(scene,rvec,tvec,camera,cv::noArray(),pixels);
    for (int i=0; i<20; ++i) pixels[i]+=cv::Point2f(80+i*2,-60-i*3);
    cv::setRNGSeed(42);
    auto pnp=feature_motion_detail::estimatePnPRansac(scene,pixels,K);
    check(pnp.solved && pnp.inliers.size()==80,"PnP rejects incorrect 3D-2D matches");
    cv::Mat known_rotation;
    cv::Rodrigues(rvec,known_rotation);
    for (int r=0; r<3; ++r) {
        check(std::abs(pnp.transform(r,3)-tvec.at<double>(r))<0.1,
              "PnP previous->current translation keeps millimetre scale");
        for (int c=0; c<3; ++c)
            check(std::abs(pnp.transform(r,c)-known_rotation.at<double>(r,c))<1e-4,
                  "PnP rotation and transform direction match ground truth");
    }
    check(pnp.diagnostics.reprojection_error &&
          pnp.diagnostics.residuals.size()==scene.size(),"PnP histogram uses pixel residuals");
    auto pixel_bins=binRansacResiduals(pnp.diagnostics,3.0);
    check(pixel_bins.limit==10.0 && pixel_bins.overflow==20,
          "pixel histogram shows 0..10 px with outlier overflow");
    check(!drawRansacHistogram(pnp.diagnostics,3.0).empty(),"PnP histogram renders");
    check(!feature_motion_detail::estimatePnPRansac(
              std::vector<cv::Point3f>(scene.begin(),scene.begin()+5),
              std::vector<cv::Point2f>(pixels.begin(),pixels.begin()+5),K).solved,
          "PnP rejects too few correspondences without throwing OpenCV errors");

    // PnP only needs reference depth. Zero current depth at every detected
    // feature, retaining a valid pixel elsewhere so the frame can still be mapped.
    feature_operations pnp_tracker;
    pnp_tracker.get_transformation_matrix(image,depth,2.0,K);
    cv::Mat sparse_depth=cv::Mat::zeros(depth.size(),depth.type());
    sparse_depth.at<uint16_t>(0,0)=2000;
    auto visual_only=pnp_tracker.get_transformation_matrix(
        image,sparse_depth,2.1,K);
    check(visual_only.first.isApprox(Eigen::Matrix4f::Identity(),1e-3),
          "PnP needs only a timestamp and reference depth, without an IMU pose");

    FramePointcloud first, second, third;
    Eigen::Isometry3f world1=Eigen::Isometry3f::Identity(), world2=world1;
    world1.linear()=Eigen::AngleAxisf(0.5f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
    world1.translation()<<100,20,-30;
    world2.linear()=Eigen::AngleAxisf(-0.4f,Eigen::Vector3f::UnitX()).toRotationMatrix();
    world2.translation()<<-50,300,80;
    second.setWorldTransform(first,world1.inverse());
    third.setWorldTransform(second,world2.inverse()*world1);
    check(third.transformation_matrix.isApprox(world2.matrix(),1e-5),"world transform multiplication order");
    // Undefined floating-point depths must never enter a frame cloud.
    cv::Mat colors(1,5,CV_8UC3,cv::Scalar(10,20,30));
    cv::Mat floatingDepth(1,5,CV_32FC1);
    floatingDepth.at<float>(0,0)=0;
    floatingDepth.at<float>(0,1)=-1;
    floatingDepth.at<float>(0,2)=std::numeric_limits<float>::quiet_NaN();
    floatingDepth.at<float>(0,3)=std::numeric_limits<float>::infinity();
    floatingDepth.at<float>(0,4)=1000;
    auto defined=toFramePointCloud(colors,floatingDepth,2.5,K,Eigen::Matrix4f::Identity());
    check(defined.time==2.5,"frame cloud preserves image capture time");
    check(defined.untransformed_frame_pointcloud.cols()==1 &&
          defined.untransformed_frame_pointcloud(2,0)==1000,
          "zero, negative, NaN, and infinite depths are excluded");
    std::cout << "Passed: timestamp interpolation/coverage, quaternion sign, concurrent collection, delayed image regression, actual match preview, failure recovery, PnP metric motion/outliers/pixel diagnostics, world accumulation.\n";
}
