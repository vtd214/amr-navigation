#include "app_controller.hpp"

bool PiAmrController::handleImuFeedback(const uint8_t *frame)
{
    constexpr std::size_t checksum_index = 9;

    if (calculateCRC(frame, checksum_index) != frame[checksum_index]) {
        return false;
    }

    const uint32_t timestamp_ms =
        (static_cast<uint32_t>(frame[3]) << 24) |
        (static_cast<uint32_t>(frame[4]) << 16) |
        (static_cast<uint32_t>(frame[5]) << 8) |
         static_cast<uint32_t>(frame[6]);

    const int32_t encoded =
        (static_cast<int32_t>(frame[7]) << 8) |
         static_cast<int32_t>(frame[8]);

    const int32_t signed_value =
        (encoded >= 0x8000) ? encoded - 0x10000 : encoded;

    std_msgs::msg::Float64MultiArray msg;
    msg.data = {
        static_cast<double>(timestamp_ms),
        static_cast<double>(signed_value) / 1000.0
    };

    const double gyro_z = static_cast<double>(signed_value) / 1000.0;
    if (std::fabs(gyro_z) > max_gyro_z_rad_s_) {
        ++imu_frames_rejected_;
        return false;
    }
    ++imu_frames_ok_;

    imu_feedback_pub_->publish(msg);

    // sensor_msgs/Imu: only gyro z is transmitted by the STM32 (frame 0x04,
    // BMI088 hybrid-calibrated, rad/s x1000). Orientation and acceleration
    // are not provided (covariance[0] = -1 per REP-145 / sensor_msgs docs).
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = this->now();
    imu.header.frame_id = imu_frame_id_;
    imu.orientation_covariance[0] = -1.0;
    imu.angular_velocity.z = gyro_z * imu_gyro_z_scale_;
    imu.angular_velocity_covariance[0] = 1.0e6;
    imu.angular_velocity_covariance[4] = 1.0e6;
    imu.angular_velocity_covariance[8] = imu_gyro_z_variance_;
    imu.linear_acceleration_covariance[0] = -1.0;
    imu_pub_->publish(imu);
    updateYawRateLoop(imu.angular_velocity.z);
    (void)timestamp_ms;
    return true;
}
