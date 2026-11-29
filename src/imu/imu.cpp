#include <chrono>
#include <optional>

#include <Eigen/Dense>
#include "depthai/depthai.hpp"

#include "imu/imu.hpp"

namespace IMU{

    // Constructor
    ImuBuffer::ImuBuffer(){}

    // // Destructor
    // ImuBuffer::~ImuBuffer() {
    //     // Cleanup code here (if needed)
    // }



    void ImuBuffer::_push(const std::shared_ptr<dai::IMUData>& imu_reading){

        for(const auto& pkt : imu_reading->packets) {

            // Get packets of imu data
            const auto& rotationVector = pkt.rotationVector;
            const auto& acceloroMeter  = pkt.acceleroMeter;
            const auto& gyroscope = pkt.gyroscope;

            // Assign imu packet data to struct
            IMU::ImuData imu;

            // Each sensor has its own timestamp; use the accelerometer's as the sample time
            imu.t = std::chrono::duration<double>(acceloroMeter.getTimestampDevice().time_since_epoch()).count();

            imu.i    = rotationVector.i;
            imu.j    = rotationVector.j;
            imu.k    = rotationVector.k;
            imu.real = rotationVector.real;

            imu.ax = acceloroMeter.x;
            imu.ay = acceloroMeter.y;
            imu.az = acceloroMeter.z;

            imu.gx = gyroscope.x;
            imu.gy = gyroscope.y;
            imu.gz = gyroscope.z;

            imu_hist.push_back(imu);

            // Drop the oldest readings past the limit
            while(imu_hist.size() > kMaxReadings) {
                imu_hist.pop_front();
            }
        }

        // // Print the latest IMU sample at most once per second.
        // std::cout << "Accelerometer timestamp: " << acceleroTs.time_since_epoch().count() << std::endl;
        // std::cout << "Latency [ms]: " << timeDeltaToMilliS(std::chrono::steady_clock::now() - acceleroValues.getTimestamp()) << std::endl;
        // std::cout << "Accelerometer [m/s^2]: x: " << acceleroValues.x << " y: " << acceleroValues.y << " z: " << acceleroValues.z << std::endl;

        // std::cout << "Gyroscope timestamp: " << gyroTs.time_since_epoch().count() << std::endl;
        // std::cout << "Gyroscope [rad/s]: x: " << gyroValues.x << " y: " << gyroValues.y << " z: " << gyroValues.z << std::endl;
    }

    std::optional<IMU::Transform> 
    ImuBuffer::imu2transform(const std::shared_ptr<dai::IMUData>& imu_reading){

        // Check empty pointer to imu data
        if(imu_reading == nullptr) return std::nullopt;

        // add to buffer kept within imu class
        _push(imu_reading);
        if(imu_hist.empty()) return std::nullopt;

        // Get latest reading
        const ImuData& latest = imu_hist.back();

        // Create empty transformation matrix
        IMU::Transform T { .t = latest.t}; // derefernce imu reading pointer 

        // Get rotation matrix
        Eigen::Matrix3d R = Eigen::Quaterniond(
            latest.real, 
            latest.i, 
            latest.j, 
            latest.k
        ).toRotationMatrix();

        // Update only rotation component - .block<rows, cols>(start_row, start_col)
        T.trans_mat.block<3, 3>(0, 0) = R;

        return T;
    }

} // namespace IMU
