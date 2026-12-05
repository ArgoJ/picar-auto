#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <ncnn/net.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace picar_depth {

class DepthNode : public rclcpp::Node {
public:
    explicit DepthNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~DepthNode() override;

private:
    enum class OutputMode {
        kMeters,
        kLogDepth,
        kInverseDepth,
    };

    void declareAndReadParameters();
    void loadModel();
    void imageCallback(sensor_msgs::msg::Image::ConstSharedPtr msg);
    void inferenceLoop();
    void processFrame(const sensor_msgs::msg::Image &msg);
    void resizeBilinear(
        const float *src, int src_w, int src_h,
        float *dst, int dst_w, int dst_h);
    void publishColorDebug(
        const std_msgs::msg::Header &header,
        const float *depth, int w, int h);

    // ROS-Schnittstellen
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_depth_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_color_;

    // NCNN-Modell
    ncnn::Net net_;
    std::string param_path_;
    std::string bin_path_;
    std::string input_blob_;
    std::string output_blob_;

    // Topics & Konfiguration
    std::string image_topic_;
    std::string depth_topic_;
    std::string color_debug_topic_;
    int input_width_{320};
    int input_height_{320};
    int num_threads_{3};
    bool use_fp16_{true};
    bool use_int8_{false};
    bool match_input_resolution_{true};
    bool publish_color_debug_{false};
    bool use_nan_for_invalid_{false};
    OutputMode output_mode_{OutputMode::kMeters};

    std::array<float, 3> mean_vals_{0.0f, 0.0f, 0.0f};
    std::array<float, 3> norm_vals_{1.0f / 255.0f, 1.0f / 255.0f, 1.0f / 255.0f};
    bool has_nonzero_mean_{false};

    float depth_scale_{1.0f};
    float depth_offset_{0.0f};
    float min_depth_m_{0.05f};
    float max_depth_m_{10.0f};
    float color_max_depth_m_{5.0f};
    double stats_period_s_{2.0};

    // Asynchroner Worker-Thread (verwirft alte Frames statt Latenz aufzustauen)
    std::mutex mutex_;
    std::condition_variable cv_;
    sensor_msgs::msg::Image::ConstSharedPtr latest_msg_;
    bool stop_{false};
    std::thread worker_;

    // Wiederverwendete Puffer (keine per-Frame-Allokationen im Resize)
    std::vector<float> transformed_buf_;
    int cached_src_w_{0};
    int cached_src_h_{0};
    int cached_dst_w_{0};
    int cached_dst_h_{0};
    std::vector<int> x0_lut_;
    std::vector<int> x1_lut_;
    std::vector<float> wx_lut_;

    // Statistik / Diagnose
    std::atomic<uint64_t> dropped_frames_{0};
    uint64_t processed_frames_{0};
    double ema_infer_ms_{0.0};
    double ema_total_ms_{0.0};
    bool warned_negative_raw_{false};
    rclcpp::Time last_stats_time_{0, 0, RCL_STEADY_TIME};
};

}  // namespace picar_depth
