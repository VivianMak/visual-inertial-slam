#pragma once

#include <cstddef>
#include <deque>
#include <memory>
#include <optional>
#include <mutex>
#include <utility>

#include <Eigen/Dense>
#include "depthai/depthai.hpp"

#include "core/types.hpp"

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

        // Interpolate a device-clock orientation at the image capture time.
        // Reject missing coverage and gaps larger than max_gap_seconds.
        std::optional<Pose> poseAt(double time, double max_gap_seconds = 0.05) const;
        std::optional<std::pair<double, double>> timeRange() const;

        void clear() {
            std::lock_guard<std::mutex> lock(history_mutex);
            imu_hist.clear();
            orientation_history.clear();
        }
    
    private:

        // a buffer of k imu readings
        std::deque<ImuData> imu_hist;
        std::deque<Pose> orientation_history;
        mutable std::mutex history_mutex;

        // Convert raw imu data to struct ImuData and store in buffer of kMaxReadings
        void _push(const std::shared_ptr<dai::IMUData>& imu_reading);
    };

    
}