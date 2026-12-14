#include "slam/visualizations.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>
#include <stdexcept>

#include "features/feature_matching_and_detection.h"
#include "external_lib/PointCloudViewer_MOD.hpp"

namespace { using Clock=std::chrono::steady_clock; }

RansacHistogramBins binRansacResiduals(
    const RansacDiagnostics& diagnostics, double threshold)
{
    if (!std::isfinite(threshold) || threshold <= 0)
        throw std::invalid_argument("Histogram threshold must be finite and positive");
    RansacHistogramBins bins;
    bins.limit = std::max(diagnostics.reprojection_error ? 10.0 : 1000.0, threshold);
    for (std::size_t i=0; i<diagnostics.residuals.size(); ++i) {
        const double residual = diagnostics.residuals[i];
        if (!std::isfinite(residual) || residual < 0) continue;
        const bool overflow = residual >= bins.limit;
        const int index = overflow ? bins.count-1 :
            static_cast<int>(residual / bins.limit * bins.count);
        if (i < diagnostics.inliers.size() && diagnostics.inliers[i]) ++bins.inliers[index];
        else ++bins.outliers[index];
        if (overflow) ++bins.overflow;
        ++bins.total;
    }
    return bins;
}

cv::Mat drawRansacHistogram(
    const RansacDiagnostics& diagnostics,
    double threshold, const std::string& message)
{
    cv::Mat image(460, 940, CV_8UC3, cv::Scalar(28,28,28));
    const cv::Scalar text(225,225,225), green(80,210,80), orange(0,140,255);
    const auto bins = binRansacResiduals(diagnostics, threshold);
    int inlier_count = 0, peak = 1;
    for (int i=0; i<bins.count; ++i) {
        inlier_count += bins.inliers[i];
        peak = std::max(peak, bins.inliers[i]+bins.outliers[i]);
    }
    auto label = [&](const std::string& value, int x, int y,
                     cv::Scalar color, double scale=0.5) {
        cv::putText(image,value,cv::Point(x,y),cv::FONT_HERSHEY_SIMPLEX,
                    scale,color,1,cv::LINE_AA);
    };
    const bool pixels=diagnostics.reprojection_error;
    const char* unit=pixels ? "px" : "mm";
    label(pixels ? "PnP RANSAC: reprojection error (pixels)" :
        "RANSAC: distance from best translation hypothesis (mm)",20,25,text,0.6);
    if (bins.total) {
        const int required = pixels ? 6 : bins.total/2+1;
        label(cv::format("Inliers: %d/%d (%.1f%%) | need %d%s | threshold %.1f %s",
              inlier_count,bins.total,100.0*inlier_count/bins.total,required,
              pixels ? "" : " for majority",threshold,unit),
              20,50,inlier_count>=required ? green : orange);
        label(cv::format("Estimated t = [%.1f, %.1f, %.1f] mm",
              diagnostics.hypothesis_mm.x(),diagnostics.hypothesis_mm.y(),
              diagnostics.hypothesis_mm.z()),20,73,text);
    } else {
        label(message.empty() ? "No valid depth-backed matches" : message,20,50,orange);
    }
    label("Green = inliers",600,73,green);
    label("Orange = outliers",745,73,orange);

    constexpr int left=65, top=110, width=850, height=245, bottom=top+height;
    for (int tick=0; tick<=4; ++tick) {
        const int y=bottom-height*tick/4;
        cv::line(image,{left,y},{left+width,y},cv::Scalar(60,60,60));
        label(std::to_string(static_cast<int>(std::ceil(peak*tick/4.0))),10,y+4,text,0.4);
    }
    for (int i=0; i<bins.count; ++i) {
        const int x0=left+i*width/bins.count+1;
        const int x1=left+(i+1)*width/bins.count-1;
        const int green_height=static_cast<int>(height*bins.inliers[i]/static_cast<double>(peak));
        const int orange_height=static_cast<int>(height*bins.outliers[i]/static_cast<double>(peak));
        if (green_height)
            cv::rectangle(image,{x0,bottom-green_height},{x1,bottom},green,cv::FILLED);
        if (orange_height)
            cv::rectangle(image,{x0,bottom-green_height-orange_height},
                          {x1,bottom-green_height},orange,cv::FILLED);
    }
    cv::line(image,{left,top},{left,bottom},text);
    cv::line(image,{left,bottom},{left+width,bottom},text);
    const int threshold_x=left+static_cast<int>(width*threshold/bins.limit);
    cv::line(image,{threshold_x,top},{threshold_x,bottom},cv::Scalar(255,255,255),2);
    label(cv::format("%.1f %s cutoff",threshold,unit),threshold_x+5,top-8,text,0.4);
    for (int tick=0; tick<=4; ++tick)
        label(cv::format("%.0f",bins.limit*tick/4),left+tick*width/4-10,bottom+22,text,0.4);
    label("Count",10,95,text,0.4);
    label(pixels ? "Reprojection error (pixels) - lower means closer agreement" :
        "Residual distance (mm) - lower means closer agreement",170,403,text);
    label(cv::format("Rightmost bin includes all >= %.0f %s residuals (%d overflow samples)",
          bins.limit,unit,bins.overflow),65,435,text,0.45);
    return image;
}

cv::Mat drawFeatureMatchPreview(
    const cv::Mat& reference, const std::vector<cv::KeyPoint>& reference_keypoints,
    const cv::Mat& current, const std::vector<cv::KeyPoint>& keypoints,
    const std::vector<cv::DMatch>& matches, const std::string& status)
{
    cv::Mat image;
    if (reference.empty()) {
        cv::drawKeypoints(current,keypoints,image,cv::Scalar(0,255,0));
    } else {
        cv::drawMatches(reference,reference_keypoints,current,keypoints,matches,
            image,cv::Scalar(0,255,0),cv::Scalar(0,0,255),
            std::vector<char>(),cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
    }
    cv::putText(image,status,cv::Point(10,25),cv::FONT_HERSHEY_SIMPLEX,
        0.55,cv::Scalar(0,255,255),1,cv::LINE_AA);
    return image;
}

cv::Mat drawMotionMatches(
    const cv::Mat& reference, const std::vector<cv::KeyPoint>& reference_keypoints,
    const cv::Mat& gray, const std::vector<cv::KeyPoint>& keypoints,
    const std::vector<cv::DMatch>& matches,
    const std::vector<std::size_t>& inlier_indices, const std::string& status)
{
    cv::Mat image;

        if (reference.empty()) {
            cv::drawKeypoints(gray, keypoints, image, cv::Scalar(0,255,0));
        } else {
            cv::drawMatches(reference, reference_keypoints, gray, keypoints,
                matches, image, cv::Scalar(0,128,255), cv::Scalar(0,0,255),
                std::vector<char>(), cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
            std::vector<cv::DMatch> inliers;
            for (auto i : inlier_indices) inliers.push_back(matches.at(i));
            if (!inliers.empty())
                cv::drawMatches(reference, reference_keypoints, gray, keypoints,
                    inliers, image, cv::Scalar(0,255,0), cv::Scalar(0,0,255),
                    std::vector<char>(), cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS |
                    cv::DrawMatchesFlags::DRAW_OVER_OUTIMG);
        }
        cv::putText(image, status, cv::Point(10,25),
            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0,255,255), 1, cv::LINE_AA);
    
    return image;
}

struct Visualizations::Impl {
    const bool enabled;
    std::optional<PointCloudViewer> viewer;
    Clock::time_point last_depth_status = Clock::now()-std::chrono::seconds(1);

    explicit Impl(bool enabled) : enabled(enabled) {
        if (!enabled) return;
        viewer.emplace(1280,720,"World Map + Camera Path (cyan path, red camera)");
        cv::namedWindow("Feature Matches",cv::WINDOW_NORMAL);
        cv::resizeWindow("Feature Matches",1280,480);
        cv::namedWindow("RANSAC Histogram",cv::WINDOW_NORMAL);
        cv::resizeWindow("RANSAC Histogram",940,460);
        cv::namedWindow("Depth (0-5 m)",cv::WINDOW_NORMAL);
        cv::resizeWindow("Depth (0-5 m)",640,480);
    }
    ~Impl() {
        if (!enabled) return;
        // Do not let a window-close exception terminate stack unwinding.
        try {
            cv::destroyWindow("Feature Matches");
            cv::destroyWindow("RANSAC Histogram");
            cv::destroyWindow("Depth (0-5 m)");
        } catch (const cv::Exception&) {}
    }
};

Visualizations::Visualizations(bool enabled) : impl_(std::make_unique<Impl>(enabled)) {}
Visualizations::~Visualizations() = default;
bool Visualizations::renderOnce() { return !impl_->enabled || impl_->viewer->renderOnce(); }

bool Visualizations::showDepth(const cv::Mat& depth, double rgb_depth_delta_ms) {
    // makes a matrix of valid depths which are those which are not 0
    const cv::Mat valid = depth != 0;
    // counts pixels not equal to 0
    const int count = cv::countNonZero(valid);
    // finds the minimum ad maximum depth to make a heatmap
    double min_depth=0, max_depth=0;
    if (count) cv::minMaxLoc(depth,&min_depth,&max_depth,nullptr,nullptr,valid);
    // the depth status line still prints when the windows are off
    if (Clock::now()-impl_->last_depth_status >= std::chrono::seconds(1)) {
        std::cout << "Depth: " << count << "/" << depth.total()
                  << " valid (" << 100.0*count/depth.total()
                  << "%), range=" << min_depth << ".." << max_depth
                  << " mm, RGB-depth delta=" << rgb_depth_delta_ms << " ms" << std::endl;
        impl_->last_depth_status = Clock::now();
    }
    if (!impl_->enabled) return true;
    cv::Mat scaled, preview;
    // scaling depth in mm to color value from 0 to 255.
    //  CV_8U is a 8 bit integer which stores values from 0 to 255
    depth.convertTo(scaled,CV_8U,255.0/5000.0);
    // converts matrix to colotmap stored in preview
    cv::applyColorMap(scaled,preview,cv::COLORMAP_TURBO);
    // makes pixels with undefined depth black
    preview.setTo(cv::Scalar(0,0,0),depth==0);
    // adds text to plot
    cv::putText(preview,"Valid depth: "+std::to_string(count)+"/"+
        std::to_string(depth.total()),cv::Point(10,25),
        cv::FONT_HERSHEY_SIMPLEX,0.5,cv::Scalar(255,255,255),1,cv::LINE_AA);
    // shows heatmap image
    cv::imshow("Depth (0-5 m)",preview);
    // keeps the plot open. 
    const int key=cv::waitKey(1);
    // opens a window. if window opens successfully returns true if windows does not open successfully return false. 
    return key!=27 && cv::getWindowProperty("Feature Matches",cv::WND_PROP_VISIBLE)>=1;
}
void Visualizations::showWaiting(const cv::Mat& color, bool missing_pose) {
    if (!impl_->enabled) return;
    // add text to the images that it is waiting for aligned images.
    cv::Mat waiting=color.clone();
    cv::putText(waiting,missing_pose ? "Waiting for IMU coverage at image time" :
        "Waiting for synchronized RGB/depth",cv::Point(10,25),
        cv::FONT_HERSHEY_SIMPLEX,0.5,cv::Scalar(0,255,255),1);
    // add text to the feature matches that it is waiting for aligned images
    cv::imshow("Feature Matches",waiting);
    RansacDiagnostics waiting_diagnostics;
    waiting_diagnostics.reprojection_error=true;
    // add text to the ransac histogram that it is waiting for aligned images
    cv::imshow("RANSAC Histogram",drawRansacHistogram(waiting_diagnostics,
        3.0,"Waiting for synchronized images and image-time IMU pose"));
}
void Visualizations::showMotion(const feature_operations& features) {
    if (!impl_->enabled) return;
    if (!features.motionVisualization().empty())
        cv::imshow("Feature Matches",features.motionVisualization());
    if (!features.ransacHistogram().empty())
        cv::imshow("RANSAC Histogram",features.ransacHistogram());
}
void Visualizations::appendPose(const Pose& pose) {
    if (!impl_->enabled) return;
    const Eigen::Vector3f p=toViewerFrame(pose.t.cast<float>()*0.001f);
    impl_->viewer->appendTrajectoryPoint(Point{p.x(),p.y(),p.z(),0,220,255});
}
void Visualizations::showMap(const Eigen::Matrix<float,6,Eigen::Dynamic>& world) {
    if (!impl_->enabled) return;
    std::vector<Point> points;
    points.reserve(world.cols());
    for (Eigen::Index i=0; i<world.cols(); ++i) {
        const Eigen::Vector3f p=toViewerFrame(world.col(i).head<3>()*0.001f);
        points.push_back(Point{p.x(),p.y(),p.z(),
            static_cast<uint8_t>(world(3,i)),static_cast<uint8_t>(world(4,i)),
            static_cast<uint8_t>(world(5,i))});
    }
    impl_->viewer->setPoints(points);
}
