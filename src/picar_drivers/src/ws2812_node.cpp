#include "picar_drivers/ws2812_node.hpp"

extern "C" {
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>
}

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iostream>

namespace picar_drivers {

namespace {
constexpr uint32_t kSpiSpeedHz = 6400000;  // 6.4 MHz (1.25 us pro WS2812-Bit)
constexpr size_t kLeadZeroBytes = 24;      // 30 us LOW-Praeambel gegen SPI-Start-Glitches
constexpr size_t kTrailZeroBytes = 80;     // 100 us LOW-Reset-Latch am Ende
}  // namespace

Ws2812Node::Ws2812Node(const rclcpp::NodeOptions &options)
    : Node("ws2812_node", options)
{
    spi_device_ = declare_parameter<std::string>("spi_device", spi_device_);
    led_count_  = std::clamp<int>(declare_parameter<int>("led_count", led_count_), 1, 256);
    brightness_ = std::clamp<int>(declare_parameter<int>("brightness", brightness_), 0, 255);

    grb_buf_.assign(static_cast<size_t>(led_count_) * 3, 0);
    tx_buf_.assign(kLeadZeroBytes + grb_buf_.size() * 8 + kTrailZeroBytes, 0);
    initSpi();
    clear();

    sub_pixels_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
        "picar/ws2812/pixels", 10,
        std::bind(&Ws2812Node::onPixels, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Ws2812Node Treiber aktiv (%s, %d LEDs, max. Helligkeit=%d)",
                spi_device_.c_str(), led_count_, brightness_);
}

Ws2812Node::~Ws2812Node()
{
    clear();
    if (spi_fd_ >= 0) {
        close(spi_fd_);
        spi_fd_ = -1;
    }
}

void Ws2812Node::initSpi()
{
    if (spi_device_.empty()) {
        return;
    }

    spi_fd_ = open(spi_device_.c_str(), O_RDWR);
    if (spi_fd_ < 0) {
        RCLCPP_WARN(get_logger(), "Konnte %s nicht oeffnen (%s) – laeuft ohne Hardware-Ausgabe.",
                    spi_device_.c_str(), std::strerror(errno));
        return;
    }

    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    uint32_t speed = kSpiSpeedHz;
    ioctl(spi_fd_, SPI_IOC_WR_MODE, &mode);
    ioctl(spi_fd_, SPI_IOC_WR_BITS_PER_WORD, &bits);
    ioctl(spi_fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed);
}

void Ws2812Node::setPixel(int index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index < 0 || index >= led_count_) {
        return;
    }
    const double scale = brightness_ / 255.0;
    const size_t base = static_cast<size_t>(index) * 3;
    // WS2812 / SK6812 Farbreihenfolge: GRB
    grb_buf_[base + 0] = static_cast<uint8_t>(std::round(g * scale));
    grb_buf_[base + 1] = static_cast<uint8_t>(std::round(r * scale));
    grb_buf_[base + 2] = static_cast<uint8_t>(std::round(b * scale));
}

void Ws2812Node::show()
{
    has_shown_ = true;
    if (spi_fd_ < 0) {
        return;
    }

    // Exaktes WS2812B/SK6812-Timing bei 6.4 MHz:
    // 0 -> 0xC0 (312 ns HIGH / 938 ns LOW), 1 -> 0xF0 (625 ns HIGH / 625 ns LOW)
    for (size_t i = 0; i < grb_buf_.size(); ++i) {
        const uint8_t byte = grb_buf_[i];
        const size_t out = kLeadZeroBytes + i * 8;
        for (int bit = 0; bit < 8; ++bit) {
            tx_buf_[out + static_cast<size_t>(7 - bit)] = ((byte >> bit) & 1U) ? 0xF0 : 0xC0;
        }
    }

    struct spi_ioc_transfer tr {};
    tr.tx_buf = reinterpret_cast<uintptr_t>(tx_buf_.data());
    tr.len = static_cast<uint32_t>(tx_buf_.size());
    tr.speed_hz = kSpiSpeedHz;
    tr.bits_per_word = 8;
    ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &tr);
}

void Ws2812Node::clear()
{
    std::fill(grb_buf_.begin(), grb_buf_.end(), 0);
    show();
}

void Ws2812Node::onPixels(const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
    const auto prev = grb_buf_;
    const auto &d = msg->data;
    if (d.empty()) {
        std::fill(grb_buf_.begin(), grb_buf_.end(), 0);
    } else if (d.size() == 3) {
        for (int i = 0; i < led_count_; ++i) {
            setPixel(i, d[0], d[1], d[2]);
        }
    } else {
        std::fill(grb_buf_.begin(), grb_buf_.end(), 0);
        const int n = std::min(led_count_, static_cast<int>(d.size() / 3));
        for (int i = 0; i < n; ++i) {
            const size_t idx = static_cast<size_t>(i) * 3;
            setPixel(i, d[idx], d[idx + 1], d[idx + 2]);
        }
    }

    // Keine unnoetigen SPI-Transfers bei unveraenderten Pixeln (verhindert Glitches im Leerlauf/Off)
    if (has_shown_ && grb_buf_ == prev) {
        return;
    }
    show();
}

}  // namespace picar_drivers

static std::shared_ptr<picar_drivers::Ws2812Node> g_ws2812_node = nullptr;

void ws2812SignalHandler(int sig)
{
    (void)sig;
    if (g_ws2812_node) {
        g_ws2812_node->clear();
    }
    rclcpp::shutdown();
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    std::signal(SIGINT, ws2812SignalHandler);
    std::signal(SIGTERM, ws2812SignalHandler);

    try {
        g_ws2812_node = std::make_shared<picar_drivers::Ws2812Node>();
        rclcpp::spin(g_ws2812_node);
    } catch (const std::exception &e) {
        std::cerr << "Ws2812Node Fehler: " << e.what() << std::endl;
    }

    if (g_ws2812_node) {
        g_ws2812_node->clear();
        g_ws2812_node.reset();
    }

    rclcpp::shutdown();
    return 0;
}
