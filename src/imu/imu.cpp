#include <chrono>
#include <optional>
#include <algorithm>
#include <cmath>

#include <Eigen/Dense>
#include "depthai/depthai.hpp"

#include "imu/imu.hpp"

namespace IMU{

    /**
     * Convert raw imu data to struct ImuData and store in buffer of kMaxReadings
     * 
     * @param imu_reading: pointer to imu reading from device
     */
    void ImuBuffer::_push(const std::shared_ptr<dai::IMUData>& imu_reading){

        for(const auto& pkt : imu_reading->packets) {

            // Get packets of imu data
            const auto& rotationVector = pkt.rotationVector;
            const auto& acceloroMeter  = pkt.acceleroMeter;
            const auto& gyroscope = pkt.gyroscope;

            // Assign imu packet data to struct
            IMU::ImuData imu;

            // Timestamp the orientation using the enabled rotation-vector report.
            imu.time = std::chrono::duration<double>(rotationVector.getTimestampDevice().time_since_epoch()).count();

            imu.i = rotationVector.i;
            imu.j = rotationVector.j;
            imu.k = rotationVector.k;
            imu.real = rotationVector.real;

            // imu.ax = acceloroMeter.x;
            // imu.ay = acceloroMeter.y;
            // imu.az = acceloroMeter.z;

            // imu.gx = gyroscope.x;
            // imu.gy = gyroscope.y;
            // imu.gz = gyroscope.z;

            Eigen::Quaterniond orientation(imu.real, imu.i, imu.j, imu.k);
            if (!std::isfinite(imu.time) || !orientation.coeffs().allFinite() ||
                orientation.norm() < 1e-8) continue;
            orientation.normalize();
            // Keep interpolation history sorted; preserve the legacy latest-report API.
            if (orientation_history.empty() || imu.time > orientation_history.back().time) {
                orientation_history.push_back(Pose{.time = imu.time, .q = orientation});
                while (orientation_history.size() > 2000) orientation_history.pop_front();
            }

            imu_hist.push_back(imu);

            // Drop the oldest readings past the limit
            while(imu_hist.size() > kMaxReadings) {
                imu_hist.pop_front();
            }
        }
    }

    /**
     * Convert raw imu data to Pose.Quaternion
     * 
     * @param imu_reading: pointer to imu reading from device
     * @return a Pose in TMU format with populated quaternion, translation to-be-filled
     */
    std::optional<Pose> 
    ImuBuffer::imu2transform(const std::shared_ptr<dai::IMUData>& imu_reading){

        // Check empty pointer to imu data
        if(imu_reading == nullptr) return std::nullopt;

        std::lock_guard<std::mutex> lock(history_mutex);

        // add to buffer kept within imu class
        _push(imu_reading);
        if(imu_hist.empty()) return std::nullopt;

        // Get latest reading
        const ImuData& latest = imu_hist.back();

        // Rotation only (normalized so it is a valid rotation), translation stays zero
        Pose pose {
            .time = latest.time,
            .q = Eigen::Quaterniond(
                latest.real, 
                latest.i, 
                latest.j, 
                latest.k
            ).normalized(),
        };

        return pose;
    }

    std::optional<Pose> ImuBuffer::poseAt(double time, double max_gap_seconds) const {
        std::lock_guard<std::mutex> lock(history_mutex);
        if (!std::isfinite(time) || !std::isfinite(max_gap_seconds) ||
            max_gap_seconds <= 0.0 || orientation_history.empty()) return std::nullopt;
        auto after = std::lower_bound(orientation_history.begin(), orientation_history.end(), time,
            [](const Pose& pose, double t) { return pose.time < t; });
        if (after != orientation_history.end() && std::abs(after->time - time) < 1e-9)
            return *after;
        if (after == orientation_history.begin() || after == orientation_history.end())
            return std::nullopt; // Never substitute a newer orientation or extrapolate.
        const auto before = std::prev(after);
        const double gap = after->time - before->time;
        if (gap <= 0 || gap > max_gap_seconds) return std::nullopt;
        const double alpha = (time - before->time) / gap;
        return Pose{.time = time, .q = before->q.slerp(alpha, after->q).normalized()};
    }

    std::optional<std::pair<double, double>> ImuBuffer::timeRange() const {
        std::lock_guard<std::mutex> lock(history_mutex);
        if (orientation_history.empty()) return std::nullopt;
        return std::make_pair(orientation_history.front().time, orientation_history.back().time);
    }

} // namespace IMU
