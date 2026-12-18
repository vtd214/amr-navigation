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

    imu_feedback_pub_->publish(msg);
    return true;
}
