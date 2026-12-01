#include "picar_abs/abs_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace picar_abs {

namespace {
constexpr double kRateHz         = 50.0;
constexpr double kSpeedTauS      = 0.25;
constexpr double kLpfAlpha       = 0.35;
constexpr double kCmdTimeoutS    = 0.40;
constexpr double kImuTimeoutS    = 0.30;
constexpr double kRevMinSpeed    = 0.15;
constexpr double kRevMin         = 0.20;
constexpr double kRevMax         = 0.65;
constexpr double kMinPulseS      = 0.05;
constexpr double kMaxPulseS      = 0.10;
constexpr double kReleaseS       = 0.04;
constexpr double kStopSpeed      = 0.06;
constexpr double kMaxBrakeTimeS  = 1.20;

const char *toStr(State s)
{
    switch (s) {
        case State::INACTIVE: return "INACTIVE";
        case State::BRAKE:    return "BRAKE";
        case State::RELEASE:  return "RELEASE";
        case State::HOLD:     return "HOLD";
    }
    return "INACTIVE";
}
}  // namespace

AbsNode::AbsNode(const rclcpp::NodeOptions &options) : Node("abs_node", options)
{
    brake_btn_  = declare_parameter<int>("brake_button", brake_btn_);
    max_speed_  = std::max(0.1, declare_parameter<double>("max_speed", max_speed_));
    rev_init_   = std::clamp(declare_parameter<double>("reverse_throttle", rev_init_), kRevMin, kRevMax);
    yaw_limit_  = std::max(0.1, declare_parameter<double>("yaw_limit", yaw_limit_));
    drop_ratio_ = std::clamp(declare_parameter<double>("decel_drop_ratio", drop_ratio_), 0.2, 0.95);
    base_frame_ = declare_parameter<std::string>("base_frame", base_frame_);

    tf_buf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_sub_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);

    sub_cmd_   = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) { onCmdVel(m); });
    sub_joy_   = create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10, [this](sensor_msgs::msg::Joy::SharedPtr m) { onJoy(m); });
    sub_brake_ = create_subscription<std_msgs::msg::Bool>(
        "picar/brake", 10, [this](std_msgs::msg::Bool::SharedPtr m) { onBrakeTopic(m); });
    sub_imu_   = create_subscription<sensor_msgs::msg::Imu>(
        "picar/imu/data", 20, [this](sensor_msgs::msg::Imu::SharedPtr m) { onImu(m); });

    pub_cmd_   = create_publisher<geometry_msgs::msg::Twist>("picar/motor/cmd_vel", 10);
    pub_brake_ = create_publisher<std_msgs::msg::Float32>("picar/motor/brake", 10);
    pub_state_ = create_publisher<std_msgs::msg::String>("picar/abs/state", 10);

    t_step_ = now();
    timer_  = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / kRateHz)),
        [this]() { step(); }
    );
    RCLCPP_INFO(get_logger(), "AbsNode aktiv (Taste=%d, max_speed=%.2f)", brake_btn_, max_speed_);
}

void AbsNode::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    last_cmd_ = *msg;
    t_cmd_    = now();
    has_cmd_  = true;
    if (!braking() && state_ == State::INACTIVE) pub_cmd_->publish(*msg);
}

void AbsNode::onJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    if (brake_btn_ < 0 || static_cast<size_t>(brake_btn_) >= msg->buttons.size()) return;
    const bool prev = braking();
    joy_brake_ = (msg->buttons[static_cast<size_t>(brake_btn_)] != 0);
    if (!prev && braking()) step();
}

void AbsNode::onBrakeTopic(const std_msgs::msg::Bool::SharedPtr msg)
{
    const bool prev = braking();
    topic_brake_ = msg->data;
    if (!prev && braking()) step();
}

void AbsNode::onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    double ax = -msg->linear_acceleration.y;  // Standard picar.urdf: imu_joint yaw=+pi/2
    double wz = msg->angular_velocity.z;

    const auto &src = msg->header.frame_id;
    std::string err;
    if (!src.empty() && src != base_frame_ && tf_buf_->canTransform(base_frame_, src, tf2::TimePointZero, &err)) {
        const auto tf = tf_buf_->lookupTransform(base_frame_, src, tf2::TimePointZero);
        geometry_msgs::msg::Vector3Stamped a_in, a_out, g_in, g_out;
        a_in.vector = msg->linear_acceleration;
        g_in.vector = msg->angular_velocity;
        tf2::doTransform(a_in, a_out, tf);
        tf2::doTransform(g_in, g_out, tf);
        ax = a_out.vector.x;
        wz = g_out.vector.z;
    } else if (src == base_frame_) {
        ax = msg->linear_acceleration.x;
    }

    ax_ = has_imu_ ? (kLpfAlpha * ax + (1.0 - kLpfAlpha) * ax_) : ax;
    wz_ = has_imu_ ? (kLpfAlpha * wz + (1.0 - kLpfAlpha) * wz_) : wz;
    has_imu_ = true;
    t_imu_   = now();
}

void AbsNode::step()
{
    const auto t = now();
    const double dt = std::clamp((t - t_step_).seconds(), 0.001, 0.2);
    t_step_ = t;

    const bool cmd_ok = has_cmd_ && (t - t_cmd_).seconds() <= kCmdTimeoutS;
    const bool imu_ok = has_imu_ && (t - t_imu_).seconds() <= kImuTimeoutS;
    const double steer = cmd_ok ? last_cmd_.angular.z : 0.0;

    if (!braking()) {
        if (state_ != State::INACTIVE) {
            state_ = State::INACTIVE;
            sendBrake(0.0);
            cmd_ok ? pub_cmd_->publish(last_cmd_) : sendCmd(0.0, steer);
        }
        const double v_target = cmd_ok ? std::clamp(last_cmd_.linear.x, -max_speed_, max_speed_) : 0.0;
        v_est_ += (dt / kSpeedTauS) * (v_target - v_est_);
    } else {
        if (state_ == State::INACTIVE) {
            t_brake_ = t_phase_ = t;
            peak_decel_ = 0.0;
            rev_ = rev_init_;
            yaw_slip_release_ = false;
            dir_ = (std::abs(v_est_) > kStopSpeed) ? (v_est_ > 0.0 ? 1 : -1) : 0;
            state_ = (dir_ == 0) ? State::HOLD : State::BRAKE;
        }

        if (state_ == State::HOLD) {
            v_est_ = 0.0;
            sendBrake(1.0);
        } else {
            const double decel = -dir_ * ax_;
            const double speed = std::max(0.0, std::abs(v_est_) - (imu_ok ? std::max(0.0, decel) : 2.5) * dt);
            v_est_ = dir_ * speed;

            const double phase_s = (t - t_phase_).seconds();
            const bool yaw_slip = imu_ok && std::abs(wz_ - dir_ * steer * 1.5 * speed) > yaw_limit_;

            if (speed <= kStopSpeed || (t - t_brake_).seconds() >= kMaxBrakeTimeS) {
                state_ = State::HOLD;
                v_est_ = 0.0;
                sendBrake(1.0);
            } else if (state_ == State::BRAKE) {
                if (imu_ok && phase_s >= kMinPulseS) peak_decel_ = std::max(peak_decel_, decel);
                const bool decel_drop = imu_ok && phase_s >= kMinPulseS &&
                                        peak_decel_ >= 1.5 && decel < drop_ratio_ * peak_decel_;

                if ((phase_s >= kMinPulseS && (yaw_slip || decel_drop)) || phase_s >= kMaxPulseS) {
                    rev_ = (yaw_slip || decel_drop) ? std::max(kRevMin, rev_ - 0.10)
                                                    : std::min(kRevMax, rev_ + 0.04);
                    yaw_slip_release_ = yaw_slip;
                    state_ = State::RELEASE;
                    t_phase_ = t;
                    peak_decel_ = 0.0;
                    sendBrake(yaw_slip_release_ ? 0.0 : 0.30);
                } else if (speed > kRevMinSpeed) {
                    sendCmd(-dir_ * rev_ * max_speed_, steer);
                } else {
                    sendBrake(1.0);
                }
            } else {
                if (yaw_slip) yaw_slip_release_ = true;
                sendBrake(yaw_slip_release_ ? 0.0 : 0.30);
                if (phase_s >= kReleaseS && (!yaw_slip || phase_s >= 3.0 * kReleaseS)) {
                    state_ = State::BRAKE;
                    t_phase_ = t;
                    peak_decel_ = 0.0;
                    yaw_slip_release_ = false;
                }
            }
        }
    }

    std_msgs::msg::String s;
    s.data = toStr(state_);
    pub_state_->publish(s);
}

void AbsNode::sendCmd(double lin_x, double ang_z)
{
    geometry_msgs::msg::Twist m;
    m.linear.x  = lin_x;
    m.angular.z = ang_z;
    pub_cmd_->publish(m);
}

void AbsNode::sendBrake(double strength)
{
    std_msgs::msg::Float32 m;
    m.data = static_cast<float>(std::clamp(strength, 0.0, 1.0));
    pub_brake_->publish(m);
}

}  // namespace picar_abs

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<picar_abs::AbsNode>());
    rclcpp::shutdown();
    return 0;
}
