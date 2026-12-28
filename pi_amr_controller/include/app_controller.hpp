#ifndef PI_AMR_CONTROLLER_HPP_
#define PI_AMR_CONTROLLER_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>
#include <cstring>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>

// Custom message
#include "amr_common/msg/wheel_telemetry.hpp"
#include <std_msgs/msg/float64_multi_array.hpp>

class PiAmrController : public rclcpp::Node
{
public:
    explicit PiAmrController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~PiAmrController();

private:
    void initSerial();
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void pidCallback(const amr_common::msg::WheelTelemetry::SharedPtr msg);
    
    void sendTargetVelocity(const double &vx, const double &vy, const double &wz);
    void sendWheelPidParameters(const std::array<double, 4>& kp,
                             const std::array<double, 4>& ki,
                             const std::array<double, 4>& kd);
    // Send a frame now, or (uart_half_duplex) keep it until the RS485 line is free.
    void queueFrame(std::vector<uint8_t>& slot, const uint8_t* frame, std::size_t len);
    void serialPoll();
    void processSerialData(); // Hàm bóc tách dữ liệu linh hoạt (vận tốc & PID)
    
    bool handleImuFeedback(const uint8_t *frame); //moi them
    void updateYawRateLoop(double gyro_z_rad_s);
    double yawRateLoopOutput() const;
    void applyCommand();

    void updateLoop();
    uint8_t calculateCRC(const uint8_t* data, std::size_t length);
    static uint16_t calculateCRC16(const uint8_t* data, std::size_t length);
    // Fill frame[1] and the checksum for the configured format; frame must
    // have room for payload_len + 2 bytes. Returns the bytes to send.
    std::size_t finishFrame(uint8_t* frame, std::size_t payload_len) const;
    // Checksum of a received frame whose legacy (XOR) size is legacy_len.
    static bool frameValid(const uint8_t* frame, std::size_t legacy_len, bool crc16);
    int16_t velocityToInt16(double velocity_m_s);

    // Serial parameters
    int serial_fd_{-1};
    // "xor": AA 55 ... xor8 (legacy). "crc16": AA 56 ... CRC-16/CCITT-FALSE
    // big-endian. Received frames are accepted in both formats.
    std::string uart_checksum_{"xor"};
    bool tx_crc16_{false};
    uint64_t rx_crc16_frames_{0}, rx_xor_frames_{0};
    std::string port_name_;
    std::vector<uint8_t> serial_rx_buffer_;
    // The link is two-wire RS485 (half duplex): the STM32 sends a burst of up
    // to ~2.1 ms every 20 ms without listening first, so a command written at
    // a random time destroys both frames. With uart_half_duplex the port is
    // polled every 2 ms and a pending frame goes out only in the quiet gap
    // kTxQuietMin..kTxQuietMax after the last received byte. If nothing is
    // received for kTxSilent the frame is sent anyway (stop must get through).
    bool uart_half_duplex_{false};
    static constexpr std::chrono::milliseconds kTxQuietMin{3};
    static constexpr std::chrono::milliseconds kTxQuietMax{9};
    static constexpr std::chrono::milliseconds kTxSilent{60};
    std::vector<uint8_t> tx_velocity_, tx_pid_;  // latest pending frames, empty = none
    std::chrono::steady_clock::time_point last_rx_{};
    bool tx_slot_used_{false};                   // one frame per STM32 burst
    uint64_t tx_in_gap_{0}, tx_blind_{0};
    rclcpp::TimerBase::SharedPtr serial_timer_;

    // Robot parameters
    double radius_{0.05};
    double base_x_{0.2};
    double base_y_{0.2};

    // Lateral sign between REP-103 linear.y and the STM32 kinematics.
    // -1.0 keeps the historic command negation; the same sign is applied to
    // the odometry vy so that odom reports REP-103 (+y = left).
    double lateral_sign_{-1.0};

    // Telemetry plausibility (reject frames that slipped past the XOR checksum)
    double max_wheel_speed_mps_{2.0};
    double max_gyro_z_rad_s_{10.0};
    uint64_t wheel_frames_ok_{0}, wheel_frames_rejected_{0};
    uint64_t imu_frames_ok_{0}, imu_frames_rejected_{0};

    // IMU output
    std::string imu_frame_id_{"imu_link"};
    double imu_gyro_z_scale_{1.0};
    double imu_gyro_z_variance_{1.0e-4};

    // Odometry covariances and TF
    bool publish_tf_{true};
    double odom_vx_variance_{1.0e-3};
    double odom_vy_variance_{4.0e-3};
    double odom_wz_variance_{1.0e3};
    double odom_pose_xy_variance_{1.0e-2};
    double odom_pose_yaw_variance_{1.0e3};

    // Yaw-rate loop (O layout): the commanded wz is corrected with the IMU
    // gyro z so that the body turns at the requested rate despite roller slip.
    // wz_sent = wz_cmd + kp*e + ki*integral(e), e = wz_cmd - gyro_z.
    bool yaw_rate_loop_enable_{false};
    double yaw_rate_kp_{1.0};
    double yaw_rate_ki_{4.0};
    double yaw_rate_max_cmd_{1.2};        // |wz_sent| limit, rad/s
    double yaw_rate_deadband_{0.02};      // |wz_cmd| below this: loop off
    double yaw_rate_imu_timeout_s_{0.15};
    // The loop may send wz opposite to the request, down to
    // -reverse_ratio x |wz_cmd|. Needed when the spin-drift compensation
    // itself turns the body faster than requested. 0 = never reverse.
    double yaw_rate_reverse_ratio_{0.0};
    double yaw_rate_integral_{0.0};
    double yaw_rate_last_gyro_{0.0};
    rclcpp::Time yaw_rate_last_imu_time_{0, 0, RCL_ROS_TIME};
    bool yaw_rate_have_imu_{false};
    double yaw_rate_wz_sent_{0.0};
    // Stall guard: output at the ceiling while the body turns at less than
    // stall_ratio of the request for longer than stall_time_s -> stop the
    // rotation (wz sent = 0) until the next new rotation request.
    double yaw_rate_stall_ratio_{0.3};
    double yaw_rate_stall_time_s_{3.0};
    double yaw_rate_stall_elapsed_{0.0};
    bool yaw_rate_stalled_{false};

    // Spin-drift compensation (m/s per rad/s of commanded wz), applied in the
    // REP-103 body frame before lateral_sign_. 0 = disabled (default).
    double rotate_vx_comp_{0.0};
    double rotate_vy_comp_{0.0};
    // Sign-independent forward drift: vx += rotate_vx_comp_abs x |wz|.
    double rotate_vx_comp_abs_{0.0};
    // Spin-drift compensation applies only while |(vx, vy)| cmd <= this (m/s).
    double rotate_comp_linear_deadband_{0.01};
    // "sent": scale with the wz sent to the STM32 (after the yaw-rate loop);
    // "cmd": scale with the wz requested on /cmd_vel.
    std::string rotate_comp_source_{"sent"};
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr yaw_rate_debug_pub_;

    // Heading hold (2026-12-21): with a translation command and no rotation
    // command, the yaw-rate loop holds the gyro heading captured when the
    // translation started (target rate = kp x heading error).
    bool heading_hold_enable_{false};
    double heading_hold_kp_{1.5};            // rad/s per rad of heading error
    double heading_hold_max_rate_{0.3};      // |rate target| limit, rad/s
    double heading_hold_linear_min_{0.005};  // |(vx, vy)| cmd above this, m/s
    bool heading_hold_active_{false};
    double imu_yaw_{0.0};                    // integrated gyro z, rad
    double heading_ref_{0.0};
    // Feed-forward against the yaw that a lateral command causes:
    // wz sent += vy_yaw_ff x vy drive (rad/s per m/s, REP-103).
    double vy_yaw_ff_{0.0};
    // Strafe compensation: the lateral command actually driven is
    // vy_gain x vy cmd (the O layout only converts part of it into motion),
    // and vx_per_vy x that drive is added to vx against the along-track
    // drift it causes. 1.0 / 0.0 = off.
    double vy_gain_{1.0};
    // vy_yaw_ff x vy drive for the current command (rad/s); inside the hold
    // it is part of the loop output so the clamp and anti-windup see it.
    double yaw_ff_{0.0};
    double vx_per_vy_{0.0};
    // Wheel-speed ceiling for commands (m/s, 0 = off). Above it the linear
    // part is scaled down (direction kept) so the yaw correction still fits;
    // the motors top out near 0.45-0.5 m/s under load.
    double cmd_wheel_speed_max_{0.0};
    // Rate-loop gains used while the heading hold is on (< 0 = yaw_rate_kp /
    // yaw_rate_ki). The spin gains made the hold ring at 0.7-1.2 s.
    double heading_hold_rate_kp_{-1.0};
    double heading_hold_rate_ki_{-1.0};
    double rateKp() const { return (heading_hold_active_ && heading_hold_rate_kp_ >= 0.0) ? heading_hold_rate_kp_ : yaw_rate_kp_; }
    double rateKi() const { return (heading_hold_active_ && heading_hold_rate_ki_ >= 0.0) ? heading_hold_rate_ki_ : yaw_rate_ki_; }
    // Re-apply the last /cmd_vel at the 50 Hz loop while it is younger than
    // this (s), so the yaw loop keeps correcting between sparse teleop
    // messages; when it expires a zero command is sent once. 0 = off (send
    // only on /cmd_vel, as before).
    double cmd_vel_timeout_s_{0.0};
    double cmd_vx_{0.0}, cmd_vy_{0.0}, cmd_wz_{0.0};
    rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
    bool cmd_active_{false};
    // Wheel radius the STM32 firmware uses to turn m/s into rpm. When > 0,
    // commands are scaled by firmware_wheel_radius / wheel_radius so the
    // real speed matches the request. 0 = no scaling.
    double firmware_wheel_radius_{0.0};

    // Speeds & Pose
    double target_vx_{0.0}, target_vy_{0.0}, target_wz_{0.0};
    double target_v_[4]{0.0, 0.0, 0.0, 0.0};
    double current_v1_{0.0}, current_v2_{0.0}, current_v3_{0.0}, current_v4_{0.0};
    double current_kp_{0.0}, current_ki_{0.0}, current_kd_{0.0};

    // Odometry state
    double x_{0.0}, y_{0.0}, yaw_{0.0};
    rclcpp::Time last_time_;

    // ROS 2 communications
    
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr imu_feedback_pub_; //moi them 16/11
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::TimerBase::SharedPtr stats_timer_;
    rclcpp::Publisher<amr_common::msg::WheelTelemetry>::SharedPtr wheel_telemetry_pub_; // Unified topic
    // rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr get_pid_pub_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<amr_common::msg::WheelTelemetry>::SharedPtr pid_sub_;
    
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
};

#endif // PI_AMR_CONTROLLER_HPP_
