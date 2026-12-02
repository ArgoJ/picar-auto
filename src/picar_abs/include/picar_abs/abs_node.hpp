#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

namespace picar_abs {

class AbsNode : public rclcpp::Node {
public:
    explicit AbsNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    void step();
    void sendBrake(double strength);
    bool braking() const { return joy_brake_ || topic_brake_; }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_brake_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_brake_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
    rclcpp::TimerBase::SharedPtr timer_;

    int brake_btn_{1};
    double wheel_radius_{0.040};
    double max_speed_{1.0};
    double yaw_limit_{1.8};

    bool joy_brake_{false}, topic_brake_{false}, active_{false}, releasing_{false};
    geometry_msgs::msg::Twist last_cmd_{};
    rclcpp::Time t_cmd_{0, 0, RCL_ROS_TIME}, t_imu_{0, 0, RCL_ROS_TIME};
    rclcpp::Time t_step_{0, 0, RCL_ROS_TIME}, t_release_{0, 0, RCL_ROS_TIME};
    rclcpp::Time t_brake_on_{0, 0, RCL_ROS_TIME};

    double ax_{0.0}, wz_{0.0};
    double wheel_omega_{0.0};   // Geschaetzte Raddrehzahl [rad/s] (v = omega * R)
    double peak_alpha_{0.0};    // Peak-Winkelverzoegerung |a_x| / R [rad/s^2]
    double brake_{0.0};         // Reine Bremskraft in [0.0, 1.0] (nie negativ)
    int dir_{0};                // Fahrtrichtung +1 / -1 / 0
};

}  // namespace picar_abs
