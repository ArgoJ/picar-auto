#pragma once

#include <cstdint>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace picar_ws2812 {

class Ws2812ModeNode : public rclcpp::Node {
public:
    explicit Ws2812ModeNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    enum class Mode { Off = 0, Normal = 1, Breathing = 2, Police = 3 };

    void render(bool force = false);
    void advanceMode();
    void sendColor(uint8_t r, uint8_t g, uint8_t b);
    void publishStatus();
    static const char *modeName(Mode m);

    void onJoy(const sensor_msgs::msg::Joy::SharedPtr msg);
    void onBrake(const std_msgs::msg::Float32::SharedPtr msg);
    void onModeCmd(const std_msgs::msg::String::SharedPtr msg);
    void onNextMode(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    int mode_btn_{9};
    bool last_btn_{false};
    rclcpp::Time t_last_btn_{0, 0, RCL_ROS_TIME};

    Mode mode_{Mode::Off};
    bool abs_braking_{false};
    bool dirty_{true};
    rclcpp::Time t_brake_{0, 0, RCL_ROS_TIME};
    rclcpp::Time t_start_{0, 0, RCL_ROS_TIME};
    int police_tick_{0};
    std::string last_status_;

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_brake_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_next_mode_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr pub_pixels_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace picar_ws2812
