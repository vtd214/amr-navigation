#include <cmath>
#include "app_controller.hpp"

#include <algorithm>

PiAmrController::PiAmrController(const rclcpp::NodeOptions & options)
: Node("pi_amr_controller", options)
{
    // 1. Parameters
    this->declare_parameter<std::string>("port_name", "/dev/ttyUSB1");
    this->declare_parameter<double>("wheel_radius", 0.05);
    this->declare_parameter<double>("base_x", 0.2);
    this->declare_parameter<double>("base_y", 0.2);

    this->get_parameter("port_name", port_name_);
    this->declare_parameter<std::string>("uart_checksum", uart_checksum_);
    this->get_parameter("uart_checksum", uart_checksum_);
    if (uart_checksum_ != "xor" && uart_checksum_ != "crc16") {
        RCLCPP_WARN(this->get_logger(), "uart_checksum must be xor or crc16; got %s, using xor",
            uart_checksum_.c_str());
        uart_checksum_ = "xor";
    }
    tx_crc16_ = (uart_checksum_ == "crc16");
    this->get_parameter("wheel_radius", radius_);
    this->get_parameter("base_x", base_x_);
    this->get_parameter("base_y", base_y_);

    this->declare_parameter<double>("lateral_sign", lateral_sign_);
    this->declare_parameter<double>("max_wheel_speed_mps", max_wheel_speed_mps_);
    this->declare_parameter<double>("max_gyro_z_rad_s", max_gyro_z_rad_s_);
    this->declare_parameter<std::string>("imu_frame_id", imu_frame_id_);
    this->declare_parameter<double>("imu_gyro_z_scale", imu_gyro_z_scale_);
    this->declare_parameter<double>("imu_gyro_z_variance", imu_gyro_z_variance_);
    this->declare_parameter<bool>("publish_tf", publish_tf_);
    this->declare_parameter<double>("odom_vx_variance", odom_vx_variance_);
    this->declare_parameter<double>("odom_vy_variance", odom_vy_variance_);
    this->declare_parameter<double>("odom_wz_variance", odom_wz_variance_);
    this->declare_parameter<double>("odom_pose_xy_variance", odom_pose_xy_variance_);
    this->declare_parameter<double>("odom_pose_yaw_variance", odom_pose_yaw_variance_);
    this->get_parameter("lateral_sign", lateral_sign_);
    this->get_parameter("max_wheel_speed_mps", max_wheel_speed_mps_);
    this->get_parameter("max_gyro_z_rad_s", max_gyro_z_rad_s_);
    this->get_parameter("imu_frame_id", imu_frame_id_);
    this->get_parameter("imu_gyro_z_scale", imu_gyro_z_scale_);
    this->get_parameter("imu_gyro_z_variance", imu_gyro_z_variance_);
    this->get_parameter("publish_tf", publish_tf_);
    this->get_parameter("odom_vx_variance", odom_vx_variance_);
    this->get_parameter("odom_vy_variance", odom_vy_variance_);
    this->get_parameter("odom_wz_variance", odom_wz_variance_);
    this->get_parameter("odom_pose_xy_variance", odom_pose_xy_variance_);
    this->get_parameter("odom_pose_yaw_variance", odom_pose_yaw_variance_);
    this->declare_parameter<bool>("yaw_rate_loop_enable", yaw_rate_loop_enable_);
    this->declare_parameter<double>("yaw_rate_kp", yaw_rate_kp_);
    this->declare_parameter<double>("yaw_rate_ki", yaw_rate_ki_);
    this->declare_parameter<double>("yaw_rate_max_cmd", yaw_rate_max_cmd_);
    this->declare_parameter<double>("yaw_rate_deadband", yaw_rate_deadband_);
    this->declare_parameter<double>("yaw_rate_imu_timeout_s", yaw_rate_imu_timeout_s_);
    this->get_parameter("yaw_rate_loop_enable", yaw_rate_loop_enable_);
    this->get_parameter("yaw_rate_kp", yaw_rate_kp_);
    this->get_parameter("yaw_rate_ki", yaw_rate_ki_);
    this->get_parameter("yaw_rate_max_cmd", yaw_rate_max_cmd_);
    this->get_parameter("yaw_rate_deadband", yaw_rate_deadband_);
    this->get_parameter("yaw_rate_imu_timeout_s", yaw_rate_imu_timeout_s_);
    this->declare_parameter<double>("yaw_rate_reverse_ratio", yaw_rate_reverse_ratio_);
    this->get_parameter("yaw_rate_reverse_ratio", yaw_rate_reverse_ratio_);
    yaw_rate_reverse_ratio_ = std::clamp(yaw_rate_reverse_ratio_, 0.0, 1.0);
    this->declare_parameter<double>("yaw_rate_stall_ratio", yaw_rate_stall_ratio_);
    this->declare_parameter<double>("yaw_rate_stall_time_s", yaw_rate_stall_time_s_);
    this->get_parameter("yaw_rate_stall_ratio", yaw_rate_stall_ratio_);
    this->get_parameter("yaw_rate_stall_time_s", yaw_rate_stall_time_s_);
    this->declare_parameter<double>("rotate_vx_comp", rotate_vx_comp_);
    this->declare_parameter<double>("rotate_vy_comp", rotate_vy_comp_);
    this->get_parameter("rotate_vx_comp", rotate_vx_comp_);
    this->get_parameter("rotate_vy_comp", rotate_vy_comp_);
    this->declare_parameter<double>("rotate_vx_comp_abs", rotate_vx_comp_abs_);
    this->get_parameter("rotate_vx_comp_abs", rotate_vx_comp_abs_);
    this->declare_parameter<double>("rotate_comp_linear_deadband", rotate_comp_linear_deadband_);
    this->get_parameter("rotate_comp_linear_deadband", rotate_comp_linear_deadband_);
    this->declare_parameter<std::string>("rotate_comp_source", rotate_comp_source_);
    this->get_parameter("rotate_comp_source", rotate_comp_source_);
    if (rotate_comp_source_ != "sent" && rotate_comp_source_ != "cmd") {
        RCLCPP_WARN(this->get_logger(), "rotate_comp_source must be sent or cmd; got %s, using sent",
            rotate_comp_source_.c_str());
        rotate_comp_source_ = "sent";
    }
    this->declare_parameter<bool>("heading_hold_enable", heading_hold_enable_);
    this->declare_parameter<double>("heading_hold_kp", heading_hold_kp_);
    this->declare_parameter<double>("heading_hold_max_rate", heading_hold_max_rate_);
    this->declare_parameter<double>("heading_hold_linear_min", heading_hold_linear_min_);
    this->declare_parameter<double>("vy_yaw_ff", vy_yaw_ff_);
    this->declare_parameter<double>("vy_gain", vy_gain_);
    this->declare_parameter<double>("vx_per_vy", vx_per_vy_);
    this->declare_parameter<double>("cmd_wheel_speed_max", cmd_wheel_speed_max_);
    this->declare_parameter<double>("heading_hold_rate_kp", heading_hold_rate_kp_);
    this->declare_parameter<double>("heading_hold_rate_ki", heading_hold_rate_ki_);
    this->declare_parameter<double>("cmd_vel_timeout_s", cmd_vel_timeout_s_);
    this->declare_parameter<bool>("uart_half_duplex", uart_half_duplex_);
    this->get_parameter("uart_half_duplex", uart_half_duplex_);
    this->declare_parameter<double>("firmware_wheel_radius", firmware_wheel_radius_);
    this->get_parameter("heading_hold_enable", heading_hold_enable_);
    this->get_parameter("heading_hold_kp", heading_hold_kp_);
    this->get_parameter("heading_hold_max_rate", heading_hold_max_rate_);
    this->get_parameter("heading_hold_linear_min", heading_hold_linear_min_);
    this->get_parameter("vy_yaw_ff", vy_yaw_ff_);
    this->get_parameter("vy_gain", vy_gain_);
    this->get_parameter("vx_per_vy", vx_per_vy_);
    this->get_parameter("cmd_wheel_speed_max", cmd_wheel_speed_max_);
    this->get_parameter("heading_hold_rate_kp", heading_hold_rate_kp_);
    this->get_parameter("heading_hold_rate_ki", heading_hold_rate_ki_);
    this->get_parameter("cmd_vel_timeout_s", cmd_vel_timeout_s_);
    this->get_parameter("firmware_wheel_radius", firmware_wheel_radius_);
    if (lateral_sign_ != 1.0 && lateral_sign_ != -1.0) {
        RCLCPP_WARN(this->get_logger(), "lateral_sign must be +1 or -1; got %.3f, using -1", lateral_sign_);
        lateral_sign_ = -1.0;
    }

    // 2. Init Hardware
    initSerial();

    // 3. Init Publishers & Subscribers
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);

    //imu
    imu_feedback_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("imu/gyro_z_feedback", 10); //moi tao 16/11
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS());
    // [wz_cmd, gyro_z, wz_sent, integral]
    yaw_rate_debug_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("yaw_rate_loop/debug", 10);
    
    // Topic phản hồi cho GUI
    wheel_telemetry_pub_ = this->create_publisher<amr_common::msg::WheelTelemetry>("/wheel_telemetry", 10);
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&PiAmrController::cmdVelCallback, this, std::placeholders::_1));

    pid_sub_ = this->create_subscription<amr_common::msg::WheelTelemetry>(
        "/set_wheel_pid", 10,
        std::bind(&PiAmrController::pidCallback, this, std::placeholders::_1));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // 4. Timer Update (50Hz)
    last_time_ = this->now();
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&PiAmrController::updateLoop, this));

    if (uart_half_duplex_) {
        serial_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(2), std::bind(&PiAmrController::serialPoll, this));
    }

    // Telemetry health, every 10 s
    stats_timer_ = this->create_wall_timer(
        std::chrono::seconds(10),
        [this]() {
            RCLCPP_INFO(this->get_logger(),
                "telemetry: wheel ok=%lu rejected=%lu | imu ok=%lu rejected=%lu | rx frames xor=%lu crc16=%lu | tx in gap=%lu blind=%lu",
                static_cast<unsigned long>(wheel_frames_ok_), static_cast<unsigned long>(wheel_frames_rejected_),
                static_cast<unsigned long>(imu_frames_ok_), static_cast<unsigned long>(imu_frames_rejected_),
                static_cast<unsigned long>(rx_xor_frames_), static_cast<unsigned long>(rx_crc16_frames_),
                static_cast<unsigned long>(tx_in_gap_), static_cast<unsigned long>(tx_blind_));
        });

    RCLCPP_INFO(this->get_logger(),
        "uart_checksum=%s (tx); rx accepts xor and crc16", uart_checksum_.c_str());
    RCLCPP_INFO(this->get_logger(),
        "PiAmrController started: base_x=%.6f base_y=%.6f r=%.4f lateral_sign=%+.0f publish_tf=%s imu_frame=%s",
        base_x_, base_y_, radius_, lateral_sign_, publish_tf_ ? "true" : "false", imu_frame_id_.c_str());
    RCLCPP_INFO(this->get_logger(),
        "yaw-rate loop: %s kp=%.3f ki=%.3f max_cmd=%.3f rad/s deadband=%.3f imu_timeout=%.3f s",
        yaw_rate_loop_enable_ ? "ON" : "off", yaw_rate_kp_, yaw_rate_ki_, yaw_rate_max_cmd_,
        yaw_rate_deadband_, yaw_rate_imu_timeout_s_);
    RCLCPP_INFO(this->get_logger(), "yaw-rate stall guard: ratio=%.2f time=%.1f s",
        yaw_rate_stall_ratio_, yaw_rate_stall_time_s_);
    RCLCPP_INFO(this->get_logger(),
        "spin-drift compensation: rotate_vx_comp=%.4f rotate_vy_comp=%.4f rotate_vx_comp_abs=%.4f "
        "(m/s per rad/s of %s wz, only if |v_lin|<=%.3f); yaw_rate_reverse_ratio=%.2f",
        rotate_vx_comp_, rotate_vy_comp_, rotate_vx_comp_abs_, rotate_comp_source_.c_str(),
        rotate_comp_linear_deadband_,
        yaw_rate_reverse_ratio_);
    RCLCPP_INFO(this->get_logger(),
        "heading hold: %s kp=%.2f max_rate=%.2f linear_min=%.3f | vy_yaw_ff=%.3f vy_gain=%.3f vx_per_vy=%.3f wheel_max=%.2f hold_rate_kp=%.2f ki=%.2f | cmd_vel_timeout=%.2f s | "
        "firmware_wheel_radius=%.4f (cmd scale %.4f)",
        heading_hold_enable_ ? "on" : "off", heading_hold_kp_, heading_hold_max_rate_, heading_hold_linear_min_,
        vy_yaw_ff_, vy_gain_, vx_per_vy_, cmd_wheel_speed_max_, heading_hold_rate_kp_, heading_hold_rate_ki_, cmd_vel_timeout_s_, firmware_wheel_radius_,
        firmware_wheel_radius_ > 0.0 ? firmware_wheel_radius_ / radius_ : 1.0);
}

PiAmrController::~PiAmrController()
{
    if (serial_fd_ != -1) {
        close(serial_fd_);
        RCLCPP_INFO(this->get_logger(), "Serial port closed.");
    }
}

void PiAmrController::initSerial()
{
    // Open in Read/Write mode, no controlling terminal, non-blocking
    serial_fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd_ == -1) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", port_name_.c_str());
        return;
    }

    struct termios options;
    if (tcgetattr(serial_fd_, &options) != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to get termios attributes for: %s", port_name_.c_str());
        close(serial_fd_);
        serial_fd_ = -1;
        return;
    }

    // 1. Set Baud Rate
    cfsetispeed(&options, B115200);
    cfsetospeed(&options, B115200);

    cfmakeraw(&options);

    options.c_cflag &= ~CRTSCTS;

    options.c_cflag |= (CLOCAL | CREAD); 
    options.c_cflag &= ~PARENB;          
    options.c_cflag &= ~CSTOPB;          
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;              // 8 data bits
    options.c_cc[VMIN]  = 0;             
    options.c_cc[VTIME] = 0;             

    tcflush(serial_fd_, TCIOFLUSH);

    if (tcsetattr(serial_fd_, TCSANOW, &options) != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set termios attributes for: %s", port_name_.c_str());
        close(serial_fd_);
        serial_fd_ = -1;
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Opened and configured Serial: %s (115200, 8N1, Raw)", port_name_.c_str());
}

void PiAmrController::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    cmd_vx_ = msg->linear.x;
    cmd_vy_ = msg->linear.y;
    cmd_wz_ = msg->angular.z;
    last_cmd_time_ = this->now();
    cmd_active_ = true;
    applyCommand();
}

void PiAmrController::applyCommand()
{
    const double previous_wz = target_wz_;
    const double v_lin = std::hypot(cmd_vx_, cmd_vy_);
    const bool rotating = std::fabs(cmd_wz_) >= yaw_rate_deadband_;
    const double imu_age = yaw_rate_have_imu_ ? (this->now() - yaw_rate_last_imu_time_).seconds() : 1e9;
    const bool imu_fresh = imu_age >= 0.0 && imu_age <= yaw_rate_imu_timeout_s_;
    const bool hold = heading_hold_enable_ && yaw_rate_loop_enable_ && !rotating &&
        v_lin > heading_hold_linear_min_ && imu_fresh;

    if (hold != heading_hold_active_) {
        // Entering or leaving the hold restarts the loop.
        yaw_rate_integral_ = 0.0;
        yaw_rate_stall_elapsed_ = 0.0;
        yaw_rate_stalled_ = false;
        if (hold) {
            heading_ref_ = imu_yaw_;
        }
        RCLCPP_INFO(this->get_logger(),
            "heading hold %s: cmd (%.3f, %.3f, %.3f) imu_age=%.3f s yaw=%.1f deg ref=%.1f deg",
            hold ? "ON" : "OFF", cmd_vx_, cmd_vy_, cmd_wz_, imu_age,
            imu_yaw_ * 180.0 / M_PI, heading_ref_ * 180.0 / M_PI);
    }
    heading_hold_active_ = hold;

    if (hold) {
        const double err = std::remainder(heading_ref_ - imu_yaw_, 2.0 * M_PI);
        target_wz_ = std::clamp(heading_hold_kp_ * err, -heading_hold_max_rate_, heading_hold_max_rate_);
    } else {
        target_wz_ = cmd_wz_;
        // A new rotation request (start, stop or reversal) restarts the integral.
        if (std::fabs(target_wz_) < yaw_rate_deadband_ || (previous_wz * target_wz_) < 0.0) {
            yaw_rate_integral_ = 0.0;
            yaw_rate_stall_elapsed_ = 0.0;
            yaw_rate_stalled_ = false;
        }
    }

    const double vy_drive = vy_gain_ * cmd_vy_;
    yaw_ff_ = vy_yaw_ff_ * vy_drive;
    double wz_sent = yawRateLoopOutput();
    if (!heading_hold_active_ && vy_yaw_ff_ != 0.0) {
        wz_sent = std::clamp(wz_sent + vy_yaw_ff_ * vy_drive, -yaw_rate_max_cmd_, yaw_rate_max_cmd_);
    }
    yaw_rate_wz_sent_ = wz_sent;

    // Spin-drift compensation in the REP-103 body frame (+y = left), before
    // lateral_sign_. Only for an in-place spin (see rotate_comp_linear_deadband).
    const bool pure_spin = v_lin <= rotate_comp_linear_deadband_;
    const double wz_comp = !pure_spin ? 0.0
        : (rotate_comp_source_ == "cmd") ? cmd_wz_ : wz_sent;
    target_vx_ = cmd_vx_ + vx_per_vy_ * vy_drive +
        rotate_vx_comp_ * wz_comp + rotate_vx_comp_abs_ * std::fabs(wz_comp);
    target_vy_ = lateral_sign_ * (vy_drive + rotate_vy_comp_ * wz_comp);

    double k = (base_x_ + base_y_);

    // Wheel-speed ceiling: a saturated wheel can not follow, the front/rear
    // split that turns the O layout is lost and the robot spins (teleop at
    // vy 0.5: targets 0.65/-0.82, wheels 0.47/-0.50, +0.5..0.76 rad/s).
    // Scale the linear part so every wheel stays under the ceiling.
    if (cmd_wheel_speed_max_ > 0.0) {
        const double lin[4] = {target_vx_ - target_vy_, target_vx_ + target_vy_,
                               target_vx_ + target_vy_, target_vx_ - target_vy_};
        const double rot[4] = {-k * wz_sent, k * wz_sent, -k * wz_sent, k * wz_sent};
        double s = 1.0;
        for (int i = 0; i < 4; ++i) {
            if (std::fabs(lin[i] + rot[i]) > cmd_wheel_speed_max_ && std::fabs(lin[i]) > 1e-9) {
                const double room = std::max(0.0, cmd_wheel_speed_max_ - std::fabs(rot[i]));
                s = std::min(s, room / std::fabs(lin[i]));
            }
        }
        target_vx_ *= s;
        target_vy_ *= s;
        double w = 0.0;
        for (int i = 0; i < 4; ++i) {
            w = std::max(w, std::fabs(s * lin[i] + rot[i]));
        }
        if (w > cmd_wheel_speed_max_) {
            wz_sent *= cmd_wheel_speed_max_ / w;  // rotation alone is over the ceiling
            yaw_rate_wz_sent_ = wz_sent;
        }
    }

    // Mecanum inverse kinematics (m/s per wheel), as the STM32 computes it:
    // v1: Front Left, v2: Front Right, v3: Rear Left, v4: Rear Right
    target_v_[0] = target_vx_ - target_vy_ - k * wz_sent;
    target_v_[1] = target_vx_ + target_vy_ + k * wz_sent;
    target_v_[2] = target_vx_ + target_vy_ - k * wz_sent;
    target_v_[3] = target_vx_ - target_vy_ + k * wz_sent;

    sendTargetVelocity(target_vx_, target_vy_, wz_sent);
}

double PiAmrController::yawRateLoopOutput() const
{
    if (yaw_rate_stalled_) {
        return 0.0;  // latched until the rotation request ends or reverses
    }
    if (!yaw_rate_loop_enable_ || !yaw_rate_have_imu_ ||
        (!heading_hold_active_ && std::fabs(target_wz_) < yaw_rate_deadband_)) {
        return target_wz_;
    }
    const double age = (this->now() - yaw_rate_last_imu_time_).seconds();
    if (age < 0.0 || age > yaw_rate_imu_timeout_s_) {
        return target_wz_;  // stale IMU: open loop, never guess
    }
    const double error = target_wz_ - yaw_rate_last_gyro_;
    double out = target_wz_ + rateKp() * error + rateKi() * yaw_rate_integral_;
    // Never reverse the requested direction, never exceed the limit.
    if (heading_hold_active_) {
        // Feed-forward inside the clamp: clamping the loop first and adding
        // the ff after left +0.13 / -0.7 rad/s of authority at vy_gain 1.5
        // and the heading oscillated +-10 deg.
        return std::clamp(out + yaw_ff_, -yaw_rate_max_cmd_, yaw_rate_max_cmd_);
    }
    const double reverse = yaw_rate_reverse_ratio_ * std::fabs(target_wz_);
    if (target_wz_ > 0.0) {
        out = std::clamp(out, -reverse, yaw_rate_max_cmd_);
    } else {
        out = std::clamp(out, -yaw_rate_max_cmd_, reverse);
    }
    return out;
}

void PiAmrController::updateYawRateLoop(double gyro_z_rad_s)
{
    const rclcpp::Time now = this->now();
    double dt = yaw_rate_have_imu_ ? (now - yaw_rate_last_imu_time_).seconds() : 0.0;
    yaw_rate_last_gyro_ = gyro_z_rad_s;
    yaw_rate_last_imu_time_ = now;
    yaw_rate_have_imu_ = true;

    if (dt > 0.0 && dt <= yaw_rate_imu_timeout_s_) {
        imu_yaw_ += gyro_z_rad_s * dt;  // heading for the heading hold
    }

    if (!yaw_rate_loop_enable_ || (!heading_hold_active_ && std::fabs(target_wz_) < yaw_rate_deadband_)) {
        yaw_rate_integral_ = 0.0;
        return;
    }
    if (dt <= 0.0 || dt > yaw_rate_imu_timeout_s_) {
        return;  // first sample or gap: do not integrate across it
    }

    const double error = target_wz_ - gyro_z_rad_s;
    const double previous_integral = yaw_rate_integral_;
    yaw_rate_integral_ += error * dt;

    // Anti-windup: keep the integral only if the output is not saturated in
    // the direction the error pushes.
    const double unclamped = target_wz_ + rateKp() * error + rateKi() * yaw_rate_integral_ +
        (heading_hold_active_ ? yaw_ff_ : 0.0);
    const double out = yawRateLoopOutput();
    if (std::fabs(unclamped - out) > 1e-9 && (unclamped - out) * error > 0.0) {
        yaw_rate_integral_ = previous_integral;
    }

    // Stall guard (e.g. robot blocked by an obstacle or held).
    if (!heading_hold_active_ && std::fabs(out) >= yaw_rate_max_cmd_ - 1e-6 &&
        std::fabs(gyro_z_rad_s) < yaw_rate_stall_ratio_ * std::fabs(target_wz_)) {
        yaw_rate_stall_elapsed_ += dt;
        if (!yaw_rate_stalled_ && yaw_rate_stall_elapsed_ > yaw_rate_stall_time_s_) {
            yaw_rate_stalled_ = true;
            yaw_rate_integral_ = 0.0;
            RCLCPP_ERROR(this->get_logger(),
                "yaw-rate loop STALL: wz sent at ceiling %.2f rad/s but gyro %.3f rad/s "
                "(< %.0f%% of %.3f) for %.1f s -> rotation stopped until a new request",
                yaw_rate_max_cmd_, gyro_z_rad_s, 100.0 * yaw_rate_stall_ratio_, target_wz_,
                yaw_rate_stall_elapsed_);
        }
    } else {
        yaw_rate_stall_elapsed_ = 0.0;
    }

    std_msgs::msg::Float64MultiArray dbg;
    dbg.data = {target_wz_, gyro_z_rad_s, yawRateLoopOutput(), yaw_rate_integral_,
                heading_hold_active_ ? 1.0 : 0.0, imu_yaw_, heading_ref_, yaw_rate_wz_sent_};
    yaw_rate_debug_pub_->publish(dbg);
}

void PiAmrController::pidCallback(const amr_common::msg::WheelTelemetry::SharedPtr msg)
{
    std::array<double, 4> kp, ki, kd;
    for (int i = 0; i < 4; ++i) {
        kp[i] = msg->kp[i];
        ki[i] = msg->ki[i];
        kd[i] = msg->kd[i];
    }

    sendWheelPidParameters(kp, ki, kd);

    RCLCPP_INFO(this->get_logger(),
        "Sent 4-wheel PID to STM32:\n"
        "  W0: Kp=%.3f, Ki=%.3f, Kd=%.3f\n"
        "  W1: Kp=%.3f, Ki=%.3f, Kd=%.3f\n"
        "  W2: Kp=%.3f, Ki=%.3f, Kd=%.3f\n"
        "  W3: Kp=%.3f, Ki=%.3f, Kd=%.3f",
        kp[0], ki[0], kd[0],
        kp[1], ki[1], kd[1],
        kp[2], ki[2], kd[2],
        kp[3], ki[3], kd[3]);
}
void PiAmrController::sendTargetVelocity(const double &vx, const double &vy, const double &wz)
{
    if (serial_fd_ == -1) return;

    // Firmware turns m/s into rpm with its own wheel radius: scale so the
    // real wheel surface speed matches the request.
    const double scale = (firmware_wheel_radius_ > 0.0 && radius_ > 0.0) ? firmware_wheel_radius_ / radius_ : 1.0;
    int16_t vx_int = velocityToInt16(vx * scale);
    int16_t vy_int = velocityToInt16(vy * scale);
    int16_t wz_int = velocityToInt16(wz * scale);

    uint8_t frame[11];
    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = 0x01;
    frame[3] = (vx_int >> 8) & 0xFF;
    frame[4] = vx_int & 0xFF;
    frame[5] = (vy_int >> 8) & 0xFF;
    frame[6] = vy_int & 0xFF;
    frame[7] = (wz_int >> 8) & 0xFF;
    frame[8] = wz_int & 0xFF;
    const std::size_t frame_len = finishFrame(frame, 9);

    queueFrame(tx_velocity_, frame, frame_len);
}

void PiAmrController::queueFrame(std::vector<uint8_t>& slot, const uint8_t* frame, std::size_t len)
{
    if (!uart_half_duplex_) {
        write(serial_fd_, frame, len);
        return;
    }
    slot.assign(frame, frame + len);  // a newer command replaces a waiting one
}

void PiAmrController::serialPoll()
{
    processSerialData();
    if (serial_fd_ == -1 || (tx_velocity_.empty() && tx_pid_.empty())) return;

    const auto now = std::chrono::steady_clock::now();
    const auto quiet = now - last_rx_;
    const bool in_gap = !tx_slot_used_ && quiet >= kTxQuietMin && quiet <= kTxQuietMax;
    const bool silent = quiet > kTxSilent;
    if (!in_gap && !silent) return;

    std::vector<uint8_t>& slot = !tx_velocity_.empty() ? tx_velocity_ : tx_pid_;
    if (write(serial_fd_, slot.data(), slot.size()) == static_cast<ssize_t>(slot.size())) {
        slot.clear();
        ++(in_gap ? tx_in_gap_ : tx_blind_);
    }
    tx_slot_used_ = true;
}

void PiAmrController::sendWheelPidParameters(const std::array<double, 4>& kp,
                                             const std::array<double, 4>& ki,
                                             const std::array<double, 4>& kd)
{
    if (serial_fd_ == -1) return;

    //Byte 0:     0xAA
    //Byte 1:     0x55
    //Byte 2:     0x02 (CMD: Set PID 4 Wheels)
    //Byte 3-8:   Wheel 0 (Kp_H, Kp_L, Ki_H, Ki_L, Kd_H, Kd_L)
    //Byte 9-14:  Wheel 1 (Kp_H, Kp_L, Ki_H, Ki_L, Kd_H, Kd_L)
    //Byte 15-20: Wheel 2 (Kp_H, Kp_L, Ki_H, Ki_L, Kd_H, Kd_L)
    //Byte 21-26: Wheel 3 (Kp_H, Kp_L, Ki_H, Ki_L, Kd_H, Kd_L)
    //Byte 27:    CRC-8 (XOR sum of bytes 0 to 26)

    // Frame (28 bytes)
    uint8_t frame[29];
    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = 0x02; // CMD 0x02: Set PID 4 wheels

    int byte_idx = 3;
    for (int i = 0; i < 4; ++i) {
        int16_t kp_int = static_cast<int16_t>(kp[i] * 1000.0);
        int16_t ki_int = static_cast<int16_t>(ki[i] * 1000.0);
        int16_t kd_int = static_cast<int16_t>(kd[i] * 1000.0);

        frame[byte_idx++] = (kp_int >> 8) & 0xFF;
        frame[byte_idx++] = kp_int & 0xFF;
        frame[byte_idx++] = (ki_int >> 8) & 0xFF;
        frame[byte_idx++] = ki_int & 0xFF;
        frame[byte_idx++] = (kd_int >> 8) & 0xFF;
        frame[byte_idx++] = kd_int & 0xFF;
    }

    // Byte 27 is the XOR CRC of the first 27 bytes (indices 0 to 26)
    const std::size_t frame_len = finishFrame(frame, 27);

    queueFrame(tx_pid_, frame, frame_len);
}

void PiAmrController::processSerialData()
{
    if (serial_fd_ == -1) return;

    uint8_t buffer[128];
    int bytes_read = read(serial_fd_, buffer, sizeof(buffer));

    if (bytes_read > 0) {
        last_rx_ = std::chrono::steady_clock::now();
        tx_slot_used_ = false;
        serial_rx_buffer_.insert(serial_rx_buffer_.end(), buffer, buffer + bytes_read);
    }

    while (serial_rx_buffer_.size() >= 10) {
        const bool header_xor = serial_rx_buffer_[0] == 0xAA && serial_rx_buffer_[1] == 0x55;
        const bool header_crc16 = serial_rx_buffer_[0] == 0xAA && serial_rx_buffer_[1] == 0x56;
        if (header_xor || header_crc16) {
            uint8_t cmd = serial_rx_buffer_[2];
            const std::size_t extra = header_crc16 ? 1 : 0;

            // 1. Wheel velocity feedback (12 bytes legacy, 13 with CRC-16)
            if (cmd == 0x01) {
                if (serial_rx_buffer_.size() < 12 + extra) break;

                if (frameValid(serial_rx_buffer_.data(), 12, header_crc16)) {
                    int16_t rpm_v1 = (serial_rx_buffer_[3] << 8) | serial_rx_buffer_[4];
                    int16_t rpm_v2 = (serial_rx_buffer_[5] << 8) | serial_rx_buffer_[6];
                    int16_t rpm_v3 = (serial_rx_buffer_[7] << 8) | serial_rx_buffer_[8];
                    int16_t rpm_v4 = (serial_rx_buffer_[9] << 8) | serial_rx_buffer_[10];

                    double rpm_to_m_s = (M_PI * radius_) / 300.0;
                    const double v1 = static_cast<double>(rpm_v1) * rpm_to_m_s;
                    const double v2 = static_cast<double>(rpm_v2) * rpm_to_m_s;
                    const double v3 = static_cast<double>(rpm_v3) * rpm_to_m_s;
                    const double v4 = static_cast<double>(rpm_v4) * rpm_to_m_s;

                    // The 8-bit XOR checksum lets some misaligned frames through
                    // (observed +-11 m/s spikes = header bytes inside the payload).
                    // Drop the whole frame and keep the previous speeds.
                    if (std::fabs(v1) > max_wheel_speed_mps_ || std::fabs(v2) > max_wheel_speed_mps_ ||
                        std::fabs(v3) > max_wheel_speed_mps_ || std::fabs(v4) > max_wheel_speed_mps_) {
                        ++wheel_frames_rejected_;
                        serial_rx_buffer_.erase(serial_rx_buffer_.begin());
                        continue;
                    }
                    current_v1_ = v1;
                    current_v2_ = v2;
                    current_v3_ = v3;
                    current_v4_ = v4;
                    ++wheel_frames_ok_;
                    ++(header_crc16 ? rx_crc16_frames_ : rx_xor_frames_);

                    serial_rx_buffer_.erase(serial_rx_buffer_.begin(), serial_rx_buffer_.begin() + 12 + extra);
                    continue;
                }
            }
            // 2. PID feedback from STM32 (10 bytes legacy, 11 with CRC-16)
            else if (cmd == 0x03) {
                if (serial_rx_buffer_.size() < 10 + extra) break;

                if (frameValid(serial_rx_buffer_.data(), 10, header_crc16)) {
                    int16_t kp_int = (serial_rx_buffer_[3] << 8) | serial_rx_buffer_[4];
                    int16_t ki_int = (serial_rx_buffer_[5] << 8) | serial_rx_buffer_[6];
                    int16_t kd_int = (serial_rx_buffer_[7] << 8) | serial_rx_buffer_[8];

                    current_kp_ = static_cast<double>(kp_int) / 1000.0;
                    current_ki_ = static_cast<double>(ki_int) / 1000.0;
                    current_kd_ = static_cast<double>(kd_int) / 1000.0;
                    ++(header_crc16 ? rx_crc16_frames_ : rx_xor_frames_);

                    serial_rx_buffer_.erase(serial_rx_buffer_.begin(), serial_rx_buffer_.begin() + 10 + extra);
                    continue;
                }
            }
            // 3. IMU gyro z (10 bytes legacy, 11 with CRC-16)
            else if (cmd == 0x04) {
                const std::size_t imu_frame_size = 10 + extra;
                if (serial_rx_buffer_.size() < imu_frame_size) { break; }
                if (frameValid(serial_rx_buffer_.data(), 10, header_crc16) &&
                    handleImuFeedback(serial_rx_buffer_.data())) {
                    ++(header_crc16 ? rx_crc16_frames_ : rx_xor_frames_);
                    serial_rx_buffer_.erase(
                        serial_rx_buffer_.begin(),
                        serial_rx_buffer_.begin() + imu_frame_size);
                    continue;
                }
            }
        }
        serial_rx_buffer_.erase(serial_rx_buffer_.begin());
     }
}

void PiAmrController::updateLoop()
{
    // 1. Process feedback bytes from STM32
    processSerialData();

    // 1b. Re-apply the last command so the yaw loop / heading hold keep
    // correcting between sparse /cmd_vel messages (teleop_twist_keyboard).
    if (cmd_vel_timeout_s_ > 0.0 && cmd_active_) {
        if ((this->now() - last_cmd_time_).seconds() > cmd_vel_timeout_s_) {
            cmd_active_ = false;
            cmd_vx_ = cmd_vy_ = cmd_wz_ = 0.0;
            applyCommand();  // one explicit stop
        } else {
            applyCommand();
        }
    }

    // 2. Mecanum forward kinematics
    double current_vx = (current_v1_ + current_v2_ + current_v3_ + current_v4_) / 4.0;
    // STM32 kinematics frame -> REP-103 (+y left) via lateral_sign_
    double current_vy = lateral_sign_ * (-current_v1_ + current_v2_ + current_v3_ - current_v4_) / 4.0;
    double current_wz = (-current_v1_ + current_v2_ - current_v3_ + current_v4_) / (4.0 * (base_x_ + base_y_));

    // 3. Publish unified WheelTelemetry to /wheel_telemetry
    amr_common::msg::WheelTelemetry telem_msg;
    for (int i = 0; i < 4; ++i) {
        telem_msg.target_velocity[i] = target_v_[i];
        telem_msg.kp[i] = current_kp_;
        telem_msg.ki[i] = current_ki_;
        telem_msg.kd[i] = current_kd_;
    }
    telem_msg.current_velocity[0] = current_v1_;
    telem_msg.current_velocity[1] = current_v2_;
    telem_msg.current_velocity[2] = current_v3_;
    telem_msg.current_velocity[3] = current_v4_;

    wheel_telemetry_pub_->publish(telem_msg);

    // 4. Odometry & TF Integration
    rclcpp::Time current_time = this->now();
    double dt = (current_time - last_time_).seconds();
    last_time_ = current_time;

    double delta_x = (current_vx * cos(yaw_) - current_vy * sin(yaw_)) * dt;
    double delta_y = (current_vx * sin(yaw_) + current_vy * cos(yaw_)) * dt;
    double delta_yaw = current_wz * dt;

    x_ += delta_x;
    y_ += delta_y;
    yaw_ += delta_yaw;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw_);

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = current_time;
    t.header.frame_id = "odom";
    t.child_frame_id = "base_footprint";
    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    if (publish_tf_) {
        tf_broadcaster_->sendTransform(t);
    }

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = current_time;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = current_vx;
    odom.twist.twist.linear.y = current_vy;
    odom.twist.twist.angular.z = current_wz;

    // Covariances (row-major 6x6: x y z roll pitch yaw). Wheel yaw is not
    // observable for this O-layout chassis, so yaw / wz get huge variances.
    odom.pose.covariance[0]  = odom_pose_xy_variance_;
    odom.pose.covariance[7]  = odom_pose_xy_variance_;
    odom.pose.covariance[14] = 1.0e6;
    odom.pose.covariance[21] = 1.0e6;
    odom.pose.covariance[28] = 1.0e6;
    odom.pose.covariance[35] = odom_pose_yaw_variance_;
    odom.twist.covariance[0]  = odom_vx_variance_;
    odom.twist.covariance[7]  = odom_vy_variance_;
    odom.twist.covariance[14] = 1.0e6;
    odom.twist.covariance[21] = 1.0e6;
    odom.twist.covariance[28] = 1.0e6;
    odom.twist.covariance[35] = odom_wz_variance_;

    odom_pub_->publish(odom);
}

uint8_t PiAmrController::calculateCRC(const uint8_t* data, std::size_t length)
{
    uint8_t crc = 0x00;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= data[i];
    }
    return crc;
}

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0.
uint16_t PiAmrController::calculateCRC16(const uint8_t* data, std::size_t length)
{
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

std::size_t PiAmrController::finishFrame(uint8_t* frame, std::size_t payload_len) const
{
    if (tx_crc16_) {
        frame[1] = 0x56;
        const uint16_t crc = calculateCRC16(frame, payload_len);
        frame[payload_len] = static_cast<uint8_t>(crc >> 8);
        frame[payload_len + 1] = static_cast<uint8_t>(crc & 0xFF);
        return payload_len + 2;
    }
    frame[1] = 0x55;
    uint8_t x = 0;
    for (std::size_t i = 0; i < payload_len; ++i) { x ^= frame[i]; }
    frame[payload_len] = x;
    return payload_len + 1;
}

bool PiAmrController::frameValid(const uint8_t* frame, std::size_t legacy_len, bool crc16)
{
    const std::size_t payload_len = legacy_len - 1;
    if (crc16) {
        const uint16_t rx = static_cast<uint16_t>((frame[payload_len] << 8) | frame[payload_len + 1]);
        return calculateCRC16(frame, payload_len) == rx;
    }
    uint8_t x = 0;
    for (std::size_t i = 0; i < payload_len; ++i) { x ^= frame[i]; }
    return x == frame[payload_len];
}

int16_t PiAmrController::velocityToInt16(double velocity_m_s)
{
    return static_cast<int16_t>(velocity_m_s * 1000.0);
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PiAmrController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
