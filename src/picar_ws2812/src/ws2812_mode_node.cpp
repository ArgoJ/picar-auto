#include "picar_ws2812/ws2812_mode_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace picar_ws2812 {

namespace {
constexpr double kBrakeTimeoutS = 0.30;
constexpr double kBreathPeriodS = 2.4;
constexpr double kBtnDebounceS  = 0.30;
constexpr double kTwoPi = 6.283185307179586;
}  // namespace

Ws2812ModeNode::Ws2812ModeNode(const rclcpp::NodeOptions &options)
    : Node("ws2812_mode_node", options)
{
    mode_btn_ = declare_parameter<int>("mode_button", mode_btn_);
    const std::string def = declare_parameter<std::string>("default_mode", "off");
    if (def == "normal") {
        mode_ = Mode::Normal;
    } else if (def == "breathing" || def == "atmen") {
        mode_ = Mode::Breathing;
    } else if (def == "police" || def == "polizei") {
        mode_ = Mode::Police;
    } else {
        mode_ = Mode::Off;
    }

    sub_joy_ = create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10,
        std::bind(&Ws2812ModeNode::onJoy, this, std::placeholders::_1));

    sub_brake_ = create_subscription<std_msgs::msg::Float32>(
        "picar/motor/brake", 10,
        std::bind(&Ws2812ModeNode::onBrake, this, std::placeholders::_1));

    sub_mode_ = create_subscription<std_msgs::msg::String>(
        "picar/ws2812/mode", 10,
        std::bind(&Ws2812ModeNode::onModeCmd, this, std::placeholders::_1));

    srv_next_mode_ = create_service<std_srvs::srv::Trigger>(
        "picar/ws2812/next_mode",
        std::bind(&Ws2812ModeNode::onNextMode, this, std::placeholders::_1, std::placeholders::_2));

    pub_pixels_ = create_publisher<std_msgs::msg::UInt8MultiArray>("picar/ws2812/pixels", 10);
    pub_status_ = create_publisher<std_msgs::msg::String>("picar/ws2812/status", 10);

    t_start_ = now();
    render(true);
    // 25 Hz (40 ms) passt zum 40 ms Polizei-Takt und sanftem Atmen
    timer_ = create_wall_timer(std::chrono::milliseconds(40), [this]() { render(false); });
    RCLCPP_INFO(get_logger(), "Ws2812ModeNode aktiv (Modus=%s)", modeName(mode_));
}

const char *Ws2812ModeNode::modeName(Mode m)
{
    switch (m) {
        case Mode::Off:       return "off";
        case Mode::Normal:    return "normal";
        case Mode::Breathing: return "breathing";
        case Mode::Police:    return "police";
    }
    return "off";
}

void Ws2812ModeNode::sendColor(uint8_t r, uint8_t g, uint8_t b)
{
    std_msgs::msg::UInt8MultiArray msg;
    msg.data = {r, g, b};
    pub_pixels_->publish(msg);
}

void Ws2812ModeNode::publishStatus()
{
    const std::string status = abs_braking_ ? "abs_brake" : modeName(mode_);
    if (status == last_status_) {
        return;
    }
    last_status_ = status;
    std_msgs::msg::String msg;
    msg.data = status;
    pub_status_->publish(msg);
}

void Ws2812ModeNode::render(bool force)
{
    const auto t = now();
    if (abs_braking_ && t_brake_.nanoseconds() > 0 && (t - t_brake_).seconds() > kBrakeTimeoutS) {
        abs_braking_ = false;
        dirty_ = true;
    }

    const bool refresh = (police_tick_ % 12 == 0);
    if (abs_braking_) {
        // ABS-Bremsung aktiv -> immer kraeftig rot leuchten (auch im Modus "off")
        if (force || dirty_ || refresh) {
            sendColor(255, 0, 0);
            dirty_ = false;
        }
        police_tick_ = (police_tick_ + 1) % 48;
    } else if (mode_ == Mode::Off) {
        if (force || dirty_ || refresh) {
            sendColor(0, 0, 0);
            dirty_ = false;
        }
        police_tick_ = (police_tick_ + 1) % 48;
    } else if (mode_ == Mode::Normal) {
        if (force || dirty_ || refresh) {
            sendColor(140, 140, 140);
            dirty_ = false;
        }
        police_tick_ = (police_tick_ + 1) % 48;
    } else if (mode_ == Mode::Breathing) {
        const double elapsed = (t - t_start_).seconds();
        const double phase = std::fmod(std::max(0.0, elapsed), kBreathPeriodS) / kBreathPeriodS;
        const double ratio = 0.5 * (1.0 - std::cos(kTwoPi * phase));
        sendColor(
            0,
            static_cast<uint8_t>(std::round(110.0 * ratio)),
            static_cast<uint8_t>(std::round(180.0 * ratio)));
        dirty_ = false;
    } else if (mode_ == Mode::Police) {
        // 3x Blau blitzen (40ms an/aus), 80ms Pause, 3x Rot blitzen, 80ms Pause
        const int step = police_tick_ % 16;
        police_tick_ = (police_tick_ + 1) % 16;
        if (step == 0 || step == 2 || step == 4) {
            sendColor(0, 0, 200);
        } else if (step == 8 || step == 10 || step == 12) {
            sendColor(200, 0, 0);
        } else {
            sendColor(0, 0, 0);
        }
        dirty_ = false;
    }

    publishStatus();
}

void Ws2812ModeNode::onBrake(const std_msgs::msg::Float32::SharedPtr msg)
{
    const bool braking = msg->data > 0.001f;
    if (braking) {
        t_brake_ = now();
    }
    if (braking != abs_braking_) {
        abs_braking_ = braking;
        dirty_ = true;
        render(true);
    }
}

void Ws2812ModeNode::onModeCmd(const std_msgs::msg::String::SharedPtr msg)
{
    const std::string &s = msg->data;
    if (s == "off" || s == "aus") {
        mode_ = Mode::Off;
    } else if (s == "normal") {
        mode_ = Mode::Normal;
    } else if (s == "breathing" || s == "atmen") {
        mode_ = Mode::Breathing;
        t_start_ = now();
    } else if (s == "police" || s == "polizei") {
        mode_ = Mode::Police;
        police_tick_ = 0;
    } else {
        RCLCPP_WARN(get_logger(), "Unbekannter WS2812-Modus: '%s' (erlaubt: off, normal, breathing, police)",
                    s.c_str());
        return;
    }
    dirty_ = true;
    render(true);
}

void Ws2812ModeNode::advanceMode()
{
    mode_ = static_cast<Mode>((static_cast<int>(mode_) + 1) % 4);
    t_start_ = now();
    police_tick_ = 0;
    dirty_ = true;
    render(true);
    RCLCPP_INFO(get_logger(), "WS2812 Modus: %s", modeName(mode_));
}

void Ws2812ModeNode::onJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    if (mode_btn_ < 0 || static_cast<size_t>(mode_btn_) >= msg->buttons.size()) {
        return;  // Leere/kurze /joy-Frames komplett ignorieren
    }
    const bool pressed = (msg->buttons[static_cast<size_t>(mode_btn_)] != 0);
    const auto t = now();
    const bool cooled_down = (t_last_btn_.nanoseconds() == 0) ||
                             ((t - t_last_btn_).seconds() >= kBtnDebounceS);
    if (pressed && !last_btn_ && cooled_down) {
        t_last_btn_ = t;
        advanceMode();
    }
    last_btn_ = pressed;
}

void Ws2812ModeNode::onNextMode(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
    (void)req;
    advanceMode();
    res->success = true;
    res->message = std::string("WS2812 Modus: ") + modeName(mode_);
}

}  // namespace picar_ws2812

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<picar_ws2812::Ws2812ModeNode>());
    rclcpp::shutdown();
    return 0;
}
