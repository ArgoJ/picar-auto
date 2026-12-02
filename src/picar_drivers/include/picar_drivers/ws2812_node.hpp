#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

namespace picar_drivers {

/**
 * @brief Reiner Hardware-Treiber fuer WS2812/SK6812 RGB-LEDs ueber SPI0 MOSI.
 *        Empfaengt RGB-Bytes auf picar/ws2812/pixels:
 *        - leer []       : alle LEDs aus
 *        - 3 Bytes [r,g,b]: alle LEDs auf diese Farbe
 *        - 3*N Bytes     : Einzel-LEDs 0..N-1
 */
class Ws2812Node : public rclcpp::Node {
public:
    explicit Ws2812Node(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~Ws2812Node() override;

    void clear();

private:
    void initSpi();
    void setPixel(int index, uint8_t r, uint8_t g, uint8_t b);
    void show();
    void onPixels(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);

    std::string spi_device_{"/dev/spidev0.0"};
    int led_count_{14};
    int brightness_{120};

    int spi_fd_{-1};
    bool has_shown_{false};
    std::vector<uint8_t> grb_buf_;
    std::vector<uint8_t> tx_buf_;

    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr sub_pixels_;
};

}  // namespace picar_drivers
