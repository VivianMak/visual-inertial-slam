#pragma once

#include <cstddef>
#include <deque>
#include <memory>
#include <optional>

#include <Eigen/Dense>
#include "depthai/depthai.hpp"

#include "types.hpp"

namespace IMU{

    // Number of most recent readings kept in the buffer
    constexpr std::size_t kMaxReadings = 20;

    struct ImuData{
        double time;                 // seconds, device clock
        float i, j, k, real;      // quaternion rotation vector
        // float ax, ay, az;         // m/s^2, accelerometer
        // float gx, gy, gz;         // rad/s, gyroscope
    };


    class ImuBuffer{
    public:

        // Convert raw imu data to Pose.Quaternion
        std::optional<Pose> 
        imu2transform(const std::shared_ptr<dai::IMUData>& imu_reading);

        // Restart buffer
        void clear() { imu_hist.clear(); }
    
    private:

        // a buffer of k imu readings
        std::deque<ImuData> imu_hist;

        // Convert raw imu data to struct ImuData and store in buffer of kMaxReadings
        void _push(const std::shared_ptr<dai::IMUData>& imu_reading);
    };

    
}