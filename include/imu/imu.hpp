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

        ImuBuffer();
        // ~ImuBuffer();   // destructor to clear the buffer???

        // Absolute orientation from the latest imu reading, as a pose (rotation only, translation is zero)
        std::optional<Pose> 
        imu2transform(const std::shared_ptr<dai::IMUData>& imu_reading);
    
    private:

        // a buffer of k imu readings
        std::deque<ImuData> imu_hist;

        // Push every packet of an imu message onto the buffer
        void _push(const std::shared_ptr<dai::IMUData>& imu_reading);
    };

    
}