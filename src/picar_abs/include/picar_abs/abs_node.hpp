#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace picar_abs {

enum class State { INACTIVE, BRAKE, RELEASE, HOLD };

class AbsNode : public rclcpp::Node {
public:
    explicit AbsNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
    void onJoy(const sensor_msgs::msg::Joy::SharedPtr msg);
    void onBrakeTopic(const std_msgs::msg::Bool::SharedPtr msg);
    void onImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void step();

    void sendCmd(double lin_x, double ang_z);
    void sendBrake(double strength);
    bool braking() const { return joy_brake_ || topic_brake_; }

    std::unique_ptr<tf2_ros::Buffer> tf_buf_;
    std::shared_ptr<tf2_ros::TransformListener> tf_sub_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_brake_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_brake_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Wenige Kernparameter
    int brake_btn_{1};
    double max_speed_{1.0};
    double rev_init_{0.45};
    double yaw_limit_{1.2};
    double drop_ratio_{0.65};
    std::string base_frame_{"base_link"};

    // Zustand
    State state_{State::INACTIVE};
    bool joy_brake_{false}, topic_brake_{false}, has_cmd_{false}, has_imu_{false}, yaw_slip_release_{false};
    geometry_msgs::msg::Twist last_cmd_{};
    rclcpp::Time t_cmd_{0, 0, RCL_ROS_TIME}, t_imu_{0, 0, RCL_ROS_TIME};
    rclcpp::Time t_step_{0, 0, RCL_ROS_TIME}, t_brake_{0, 0, RCL_ROS_TIME}, t_phase_{0, 0, RCL_ROS_TIME};
    double ax_{0.0}, wz_{0.0}, v_est_{0.0}, rev_{0.45}, peak_decel_{0.0};
    int dir_{0};
};

}  // namespace picar_abs
