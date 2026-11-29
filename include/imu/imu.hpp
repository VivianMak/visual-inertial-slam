#pragma once

#include <cstddef>
#include <deque>
#include <memory>
#include <optional>

#include <Eigen/Dense>
#include "depthai/depthai.hpp"

namespace IMU{

    // Number of most recent readings kept in the buffer
    constexpr std::size_t kMaxReadings = 20;

    struct ImuData{
        double t;                 // seconds, device clock
        float i, j, k, real;      // quaternion rotation vector
        float ax, ay, az;         // m/s^2, accelerometer
        float gx, gy, gz;         // rad/s, gyroscope
    };

    struct Transform{
        double t;
        Eigen::Matrix4d trans_mat = Eigen::Matrix4d::Identity();
    };


    class ImuBuffer{
    public:

        ImuBuffer();
        // ~ImuBuffer();   // destructor to clear the buffer???

        // Build a 4x4 transform from one imu reading (rotation only, translation is zero)
        std::optional<IMU::Transform> 
        imu2transform(const std::shared_ptr<dai::IMUData>& imu_reading);
    
    private:

        // a buffer of k imu readings
        std::deque<ImuData> imu_hist;

        // Push every packet of an imu message onto the buffer
        void _push(const std::shared_ptr<dai::IMUData>& imu_reading);
    };

    
}


// // include/imu/imu.hpp
// namespace IMU {

//     class ImuBuffer {
//     public:
//         // Append every packet in a depthai message, trim old readings
//         void push(const std::shared_ptr<dai::IMUData>& imu_data);

//         // Orientation at time t (slerp between the two nearest readings)
//         std::optional<Eigen::Quaterniond> orientationAt(double t) const;

//         // Rotation from IMU frame at t1 to IMU frame at t0
//         std::optional<Eigen::Matrix3d> relativeRotation(double t0, double t1) const;

//         bool empty() const { return buffer.empty(); }
//         const ImuData& latest() const { return buffer.back(); }

//     private:
//         std::deque<ImuData> buffer;
//     };

// }