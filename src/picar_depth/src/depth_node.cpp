#include "picar_depth/depth_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <utility>

namespace picar_depth {

namespace {

// Einfache, kontrastreiche Falschfarben-Palette (nah = warm/rot, fern = kalt/blau)
void depthToRgb(float norm_0_1, uint8_t &r, uint8_t &g, uint8_t &b)
{
    const float t = std::clamp(1.0f - norm_0_1, 0.0f, 1.0f);  // 1 = nah, 0 = fern
    const float rf = std::clamp(1.5f - std::abs(4.0f * t - 3.0f), 0.0f, 1.0f);
    const float gf = std::clamp(1.5f - std::abs(4.0f * t - 2.0f), 0.0f, 1.0f);
    const float bf = std::clamp(1.5f - std::abs(4.0f * t - 1.0f), 0.0f, 1.0f);
    r = static_cast<uint8_t>(rf * 255.0f + 0.5f);
    g = static_cast<uint8_t>(gf * 255.0f + 0.5f);
    b = static_cast<uint8_t>(bf * 255.0f + 0.5f);
}

bool encodingToNcnnPixelType(const std::string &encoding, int &pixel_type, size_t &bpp)
{
    if (encoding == "bgr8") {
        pixel_type = ncnn::Mat::PIXEL_BGR2RGB;
        bpp = 3;
        return true;
    }
    if (encoding == "rgb8") {
        pixel_type = ncnn::Mat::PIXEL_RGB;
        bpp = 3;
        return true;
    }
    if (encoding == "bgra8") {
        pixel_type = ncnn::Mat::PIXEL_BGRA2RGB;
        bpp = 4;
        return true;
    }
    if (encoding == "rgba8") {
        pixel_type = ncnn::Mat::PIXEL_RGBA2RGB;
        bpp = 4;
        return true;
    }
    return false;
}

}  // namespace

DepthNode::DepthNode(const rclcpp::NodeOptions &options)
    : Node("depth_node", options)
{
    declareAndReadParameters();
    loadModel();

    // Pub RELIABLE + KeepLast(1): kompatibel mit RELIABLE- und BEST_EFFORT-Subscribern (rtabmap, Foxglove)
    const auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    pub_depth_ = create_publisher<sensor_msgs::msg::Image>(depth_topic_, pub_qos);
    if (publish_color_debug_) {
        pub_color_ = create_publisher<sensor_msgs::msg::Image>(color_debug_topic_, pub_qos);
    }

    // Sub BEST_EFFORT + KeepLast(1): verbindet sich mit RELIABLE- und BEST_EFFORT-Publishern (camera_ros, image_proc)
    const auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, sub_qos,
        std::bind(&DepthNode::imageCallback, this, std::placeholders::_1));

    last_stats_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    worker_ = std::thread(&DepthNode::inferenceLoop, this);

    RCLCPP_INFO(
        get_logger(),
        "DepthNode aktiv: %s -> %s | Input %dx%d | Threads=%d FP16=%s | Blobs '%s' -> '%s'",
        image_topic_.c_str(), depth_topic_.c_str(),
        input_width_, input_height_, num_threads_, use_fp16_ ? "on" : "off",
        input_blob_.c_str(), output_blob_.c_str());
}

DepthNode::~DepthNode()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
}

void DepthNode::declareAndReadParameters()
{
    param_path_ = declare_parameter<std::string>(
        "model_param_path", "/home/pirob/ros2_ws/models/yolo26n-depth_320/model.ncnn.param");
    bin_path_ = declare_parameter<std::string>(
        "model_bin_path", "/home/pirob/ros2_ws/models/yolo26n-depth_320/model.ncnn.bin");
    input_blob_ = declare_parameter<std::string>("input_blob", "in0");
    output_blob_ = declare_parameter<std::string>("output_blob", "out0");

    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/camera/depth/image_rect_raw");
    color_debug_topic_ = declare_parameter<std::string>("color_debug_topic", "/camera/depth/image_color");

    input_width_ = std::max(32, static_cast<int>(declare_parameter<int>("input_width", 320)));
    input_height_ = std::max(32, static_cast<int>(declare_parameter<int>("input_height", 320)));
    num_threads_ = std::max(1, static_cast<int>(declare_parameter<int>("num_threads", 3)));
    use_fp16_ = declare_parameter<bool>("use_fp16", true);
    use_int8_ = declare_parameter<bool>("use_int8", false);
    match_input_resolution_ = declare_parameter<bool>("match_input_resolution", true);
    publish_color_debug_ = declare_parameter<bool>("publish_color_debug", false);
    use_nan_for_invalid_ = declare_parameter<bool>("use_nan_for_invalid", false);

    const std::string mode_str = declare_parameter<std::string>("output_mode", "meters");
    if (mode_str == "meters") {
        output_mode_ = OutputMode::kMeters;
    } else if (mode_str == "log_depth") {
        output_mode_ = OutputMode::kLogDepth;
    } else if (mode_str == "inverse_depth") {
        output_mode_ = OutputMode::kInverseDepth;
    } else {
        RCLCPP_WARN(
            get_logger(),
            "Unbekannter output_mode '%s' (erlaubt: meters, log_depth, inverse_depth) -> nutze 'meters'",
            mode_str.c_str());
        output_mode_ = OutputMode::kMeters;
    }

    const auto mean_vec = declare_parameter<std::vector<double>>("mean_vals", {0.0, 0.0, 0.0});
    const auto norm_vec = declare_parameter<std::vector<double>>(
        "norm_vals", {1.0 / 255.0, 1.0 / 255.0, 1.0 / 255.0});
    if (mean_vec.size() == 3) {
        for (size_t i = 0; i < 3; ++i) {
            mean_vals_[i] = static_cast<float>(mean_vec[i]);
            if (mean_vals_[i] != 0.0f) {
                has_nonzero_mean_ = true;
            }
        }
    } else {
        RCLCPP_WARN(get_logger(), "mean_vals muss 3 Eintraege haben -> nutze [0, 0, 0]");
    }
    if (norm_vec.size() == 3) {
        for (size_t i = 0; i < 3; ++i) {
            norm_vals_[i] = static_cast<float>(norm_vec[i]);
        }
    } else {
        RCLCPP_WARN(get_logger(), "norm_vals muss 3 Eintraege haben -> nutze [1/255, 1/255, 1/255]");
    }

    depth_scale_ = static_cast<float>(declare_parameter<double>("depth_scale", 1.0));
    depth_offset_ = static_cast<float>(declare_parameter<double>("depth_offset", 0.0));
    min_depth_m_ = static_cast<float>(std::max(0.001, declare_parameter<double>("min_depth_m", 0.05)));
    max_depth_m_ = static_cast<float>(
        std::max(static_cast<double>(min_depth_m_) + 0.1, declare_parameter<double>("max_depth_m", 10.0)));
    color_max_depth_m_ = static_cast<float>(
        std::max(static_cast<double>(min_depth_m_) + 0.1, declare_parameter<double>("color_max_depth_m", 5.0)));
    stats_period_s_ = declare_parameter<double>("stats_period_s", 2.0);
}

void DepthNode::loadModel()
{
    if (!std::filesystem::is_regular_file(param_path_)) {
        RCLCPP_FATAL(get_logger(), "NCNN .param Datei nicht gefunden: %s", param_path_.c_str());
        throw std::runtime_error("Missing NCNN param file: " + param_path_);
    }
    if (!std::filesystem::is_regular_file(bin_path_)) {
        RCLCPP_FATAL(get_logger(), "NCNN .bin Datei nicht gefunden: %s", bin_path_.c_str());
        throw std::runtime_error("Missing NCNN bin file: " + bin_path_);
    }

    // Optionen muessen VOR load_param / load_model gesetzt werden
    net_.opt.lightmode = true;
    net_.opt.num_threads = num_threads_;
    net_.opt.openmp_blocktime = 20;
    net_.opt.use_vulkan_compute = false;
    net_.opt.use_packing_layout = true;
    net_.opt.use_fp16_packed = use_fp16_;
    net_.opt.use_fp16_storage = use_fp16_;
    net_.opt.use_fp16_arithmetic = use_fp16_;
    net_.opt.use_int8_inference = use_int8_;

    if (net_.load_param(param_path_.c_str()) != 0) {
        RCLCPP_FATAL(get_logger(), "Fehler beim Laden von %s", param_path_.c_str());
        throw std::runtime_error("Failed to load NCNN param: " + param_path_);
    }
    if (net_.load_model(bin_path_.c_str()) != 0) {
        RCLCPP_FATAL(get_logger(), "Fehler beim Laden von %s", bin_path_.c_str());
        throw std::runtime_error("Failed to load NCNN bin: " + bin_path_);
    }

    const auto &in_names = net_.input_names();
    const auto &out_names = net_.output_names();
    if (input_blob_.empty() && !in_names.empty()) {
        input_blob_ = in_names.front();
    }
    if (output_blob_.empty() && !out_names.empty()) {
        output_blob_ = out_names.front();
    }

    auto blob_exists = [](const std::vector<const char *> &names, const std::string &target) {
        return std::any_of(names.begin(), names.end(), [&](const char *n) {
            return n != nullptr && target == n;
        });
    };
    if (!in_names.empty() && !blob_exists(in_names, input_blob_)) {
        RCLCPP_WARN(
            get_logger(), "input_blob '%s' nicht im Modell -> wechsle auf '%s'",
            input_blob_.c_str(), in_names.front());
        input_blob_ = in_names.front();
    }
    if (!out_names.empty() && !blob_exists(out_names, output_blob_)) {
        RCLCPP_WARN(
            get_logger(), "output_blob '%s' nicht im Modell -> wechsle auf '%s'",
            output_blob_.c_str(), out_names.front());
        output_blob_ = out_names.front();
    }
}

void DepthNode::imageCallback(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (latest_msg_) {
            dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        }
        latest_msg_ = std::move(msg);
    }
    cv_.notify_one();
}

void DepthNode::inferenceLoop()
{
    while (true) {
        sensor_msgs::msg::Image::ConstSharedPtr msg;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this]() { return stop_ || latest_msg_ != nullptr; });
            if (stop_) {
                break;
            }
            msg = std::move(latest_msg_);
        }

        if (msg) {
            processFrame(*msg);
        }
    }
}

void DepthNode::resizeBilinear(
    const float *src, int src_w, int src_h,
    float *dst, int dst_w, int dst_h)
{
    if (src_w == dst_w && src_h == dst_h) {
        std::memcpy(dst, src, static_cast<size_t>(dst_w) * static_cast<size_t>(dst_h) * sizeof(float));
        return;
    }

    if (cached_src_w_ != src_w || cached_src_h_ != src_h ||
        cached_dst_w_ != dst_w || cached_dst_h_ != dst_h) {
        x0_lut_.resize(static_cast<size_t>(dst_w));
        x1_lut_.resize(static_cast<size_t>(dst_w));
        wx_lut_.resize(static_cast<size_t>(dst_w));

        const float scale_x = static_cast<float>(src_w) / static_cast<float>(dst_w);
        for (int x = 0; x < dst_w; ++x) {
            const float sx = std::clamp((static_cast<float>(x) + 0.5f) * scale_x - 0.5f,
                                        0.0f, static_cast<float>(src_w - 1));
            const int x0 = static_cast<int>(sx);
            x0_lut_[static_cast<size_t>(x)] = x0;
            x1_lut_[static_cast<size_t>(x)] = std::min(x0 + 1, src_w - 1);
            wx_lut_[static_cast<size_t>(x)] = sx - static_cast<float>(x0);
        }

        cached_src_w_ = src_w;
        cached_src_h_ = src_h;
        cached_dst_w_ = dst_w;
        cached_dst_h_ = dst_h;
    }

    const float scale_y = static_cast<float>(src_h) / static_cast<float>(dst_h);
    for (int y = 0; y < dst_h; ++y) {
        const float sy = std::clamp((static_cast<float>(y) + 0.5f) * scale_y - 0.5f,
                                    0.0f, static_cast<float>(src_h - 1));
        const int y0 = static_cast<int>(sy);
        const int y1 = std::min(y0 + 1, src_h - 1);
        const float wy = sy - static_cast<float>(y0);
        const float wy0 = 1.0f - wy;

        const float *row0 = src + static_cast<size_t>(y0) * static_cast<size_t>(src_w);
        const float *row1 = src + static_cast<size_t>(y1) * static_cast<size_t>(src_w);
        float *out_row = dst + static_cast<size_t>(y) * static_cast<size_t>(dst_w);

        for (int x = 0; x < dst_w; ++x) {
            const size_t ux = static_cast<size_t>(x);
            const int x0 = x0_lut_[ux];
            const int x1 = x1_lut_[ux];
            const float wx = wx_lut_[ux];
            const float top = row0[x0] + (row0[x1] - row0[x0]) * wx;
            const float bot = row1[x0] + (row1[x1] - row1[x0]) * wx;
            out_row[x] = top * wy0 + bot * wy;
        }
    }
}

void DepthNode::processFrame(const sensor_msgs::msg::Image &msg)
{
    const auto t0 = std::chrono::steady_clock::now();

    int pixel_type = 0;
    size_t bpp = 0;
    if (!encodingToNcnnPixelType(msg.encoding, pixel_type, bpp)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Nicht unterstuetztes Bild-Encoding '%s' (erwartet: bgr8, rgb8, bgra8, rgba8)",
            msg.encoding.c_str());
        return;
    }

    const int src_w = static_cast<int>(msg.width);
    const int src_h = static_cast<int>(msg.height);
    const size_t min_step = static_cast<size_t>(msg.width) * bpp;
    if (src_w <= 0 || src_h <= 0 || msg.step < min_step ||
        msg.data.size() < static_cast<size_t>(msg.step) * static_cast<size_t>(msg.height)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ungueltige Bildgroesse / step");
        return;
    }

    // 1. Preprocessing: NEON Farbkonvertierung + Resize + Normalisierung in einem Schritt
    ncnn::Mat in = ncnn::Mat::from_pixels_resize(
        msg.data.data(), pixel_type, src_w, src_h, static_cast<int>(msg.step),
        input_width_, input_height_);
    in.substract_mean_normalize(has_nonzero_mean_ ? mean_vals_.data() : nullptr, norm_vals_.data());

    // 2. Inferenz
    const auto t_inf0 = std::chrono::steady_clock::now();
    ncnn::Extractor ex = net_.create_extractor();
    if (ex.input(input_blob_.c_str(), in) != 0) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000, "ex.input('%s') fehlgeschlagen", input_blob_.c_str());
        return;
    }

    ncnn::Mat out;
    if (ex.extract(output_blob_.c_str(), out) != 0 || out.empty()) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000, "ex.extract('%s') fehlgeschlagen", output_blob_.c_str());
        return;
    }
    const auto t_inf1 = std::chrono::steady_clock::now();

    if (out.dims < 2 || out.w <= 0 || out.h <= 0 || out.elemsize != sizeof(float)) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Unerwartetes Output-Format: dims=%d w=%d h=%d c=%d elemsize=%zu",
            out.dims, out.w, out.h, out.c, out.elemsize);
        return;
    }

    // 3. Rohwerte auf dem kleinen Output-Grid in Meter umrechnen
    const int out_w = out.w;
    const int out_h = out.h;
    const size_t out_n = static_cast<size_t>(out_w) * static_cast<size_t>(out_h);
    const float *raw = static_cast<const float *>(out.data);

    transformed_buf_.resize(out_n);
    float raw_min = std::numeric_limits<float>::infinity();
    float raw_max = -std::numeric_limits<float>::infinity();

    for (size_t i = 0; i < out_n; ++i) {
        const float r = raw[i];
        if (std::isfinite(r)) {
            raw_min = std::min(raw_min, r);
            raw_max = std::max(raw_max, r);
        }

        float d = 0.0f;
        switch (output_mode_) {
            case OutputMode::kMeters:
                d = r * depth_scale_ + depth_offset_;
                break;
            case OutputMode::kLogDepth:
                d = std::exp(std::clamp(r, -10.0f, 10.0f)) * depth_scale_ + depth_offset_;
                break;
            case OutputMode::kInverseDepth:
                d = (r > 1e-6f) ? (depth_scale_ / r + depth_offset_) : 0.0f;
                break;
        }
        transformed_buf_[i] = d;
    }

    if (!warned_negative_raw_ && output_mode_ == OutputMode::kMeters && raw_min < -0.05f) {
        warned_negative_raw_ = true;
        RCLCPP_WARN(
            get_logger(),
            "Negative Rohwerte erkannt (min=%.3f, max=%.3f)! Falls das exportierte Modell Log-Depth "
            "ausgibt, bitte 'output_mode: \"log_depth\"' in depth_params.yaml setzen.",
            raw_min, raw_max);
    }

    // 4. Optional auf Original-Kameraaufloesung skalieren (fuer rtabmap_ros + camera_info)
    const int dst_w = match_input_resolution_ ? src_w : out_w;
    const int dst_h = match_input_resolution_ ? src_h : out_h;
    const size_t dst_n = static_cast<size_t>(dst_w) * static_cast<size_t>(dst_h);

    auto depth_msg = std::make_unique<sensor_msgs::msg::Image>();
    depth_msg->header = msg.header;  // Exakter Timestamp & frame_id fuer rtabmap Sync
    depth_msg->height = static_cast<uint32_t>(dst_h);
    depth_msg->width = static_cast<uint32_t>(dst_w);
    depth_msg->encoding = "32FC1";
    depth_msg->is_bigendian = 0;
    depth_msg->step = static_cast<uint32_t>(dst_w) * static_cast<uint32_t>(sizeof(float));
    depth_msg->data.resize(dst_n * sizeof(float));

    auto *dst_ptr = reinterpret_cast<float *>(depth_msg->data.data());
    resizeBilinear(transformed_buf_.data(), out_w, out_h, dst_ptr, dst_w, dst_h);

    const float invalid_val = use_nan_for_invalid_
        ? std::numeric_limits<float>::quiet_NaN()
        : 0.0f;
    for (size_t i = 0; i < dst_n; ++i) {
        const float d = dst_ptr[i];
        if (!std::isfinite(d) || d < min_depth_m_ || d > max_depth_m_) {
            dst_ptr[i] = invalid_val;
        }
    }

    // Zentrumswert (5x5 Mittelwert) fuer Diagnose-Log
    float center_sum = 0.0f;
    int center_cnt = 0;
    const int cx = dst_w / 2;
    const int cy = dst_h / 2;
    for (int dy = -2; dy <= 2; ++dy) {
        const int yy = std::clamp(cy + dy, 0, dst_h - 1);
        for (int dx = -2; dx <= 2; ++dx) {
            const int xx = std::clamp(cx + dx, 0, dst_w - 1);
            const float v = dst_ptr[static_cast<size_t>(yy) * static_cast<size_t>(dst_w) +
                                    static_cast<size_t>(xx)];
            if (std::isfinite(v) && v >= min_depth_m_) {
                center_sum += v;
                ++center_cnt;
            }
        }
    }
    const float center_m = (center_cnt > 0) ? (center_sum / static_cast<float>(center_cnt)) : 0.0f;

    if (pub_color_ && pub_color_->get_subscription_count() > 0) {
        publishColorDebug(msg.header, dst_ptr, dst_w, dst_h);
    }

    pub_depth_->publish(std::move(depth_msg));

    // 5. Latenz- & FPS-Statistik
    const auto t1 = std::chrono::steady_clock::now();
    const double infer_ms = std::chrono::duration<double, std::milli>(t_inf1 - t_inf0).count();
    const double total_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (processed_frames_ == 0) {
        ema_infer_ms_ = infer_ms;
        ema_total_ms_ = total_ms;
        RCLCPP_INFO(
            get_logger(),
            "Erster Frame fertig: raw %dx%d (c=%d) -> depth %dx%d | raw=[%.3f, %.3f] | center=%.2f m | "
            "infer=%.1f ms total=%.1f ms",
            out_w, out_h, out.c, dst_w, dst_h, raw_min, raw_max, center_m, infer_ms, total_ms);
    } else {
        ema_infer_ms_ = 0.2 * infer_ms + 0.8 * ema_infer_ms_;
        ema_total_ms_ = 0.2 * total_ms + 0.8 * ema_total_ms_;
    }
    ++processed_frames_;

    if (stats_period_s_ > 0.0) {
        const auto now_steady = rclcpp::Clock(RCL_STEADY_TIME).now();
        if ((now_steady - last_stats_time_).seconds() >= stats_period_s_) {
            last_stats_time_ = now_steady;
            const double fps = (ema_total_ms_ > 0.0) ? (1000.0 / ema_total_ms_) : 0.0;
            const uint64_t dropped = dropped_frames_.exchange(0, std::memory_order_relaxed);
            RCLCPP_INFO(
                get_logger(),
                "Depth: %.1f FPS | infer=%.1f ms total=%.1f ms | raw=[%.2f, %.2f] | center=%.2f m | dropped=%lu",
                fps, ema_infer_ms_, ema_total_ms_, raw_min, raw_max, center_m,
                static_cast<unsigned long>(dropped));
        }
    }
}

void DepthNode::publishColorDebug(
    const std_msgs::msg::Header &header,
    const float *depth, int w, int h)
{
    auto color_msg = std::make_unique<sensor_msgs::msg::Image>();
    color_msg->header = header;
    color_msg->height = static_cast<uint32_t>(h);
    color_msg->width = static_cast<uint32_t>(w);
    color_msg->encoding = "rgb8";
    color_msg->is_bigendian = 0;
    color_msg->step = static_cast<uint32_t>(w) * 3U;
    color_msg->data.resize(static_cast<size_t>(w) * static_cast<size_t>(h) * 3U);

    const float denom = std::max(1e-3f, color_max_depth_m_ - min_depth_m_);
    const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
    uint8_t *rgb = color_msg->data.data();

    for (size_t i = 0; i < n; ++i) {
        const float d = depth[i];
        if (!std::isfinite(d) || d < min_depth_m_) {
            rgb[3 * i + 0] = 0;
            rgb[3 * i + 1] = 0;
            rgb[3 * i + 2] = 0;
            continue;
        }
        const float norm = (d - min_depth_m_) / denom;
        depthToRgb(norm, rgb[3 * i + 0], rgb[3 * i + 1], rgb[3 * i + 2]);
    }

    pub_color_->publish(std::move(color_msg));
}

}  // namespace picar_depth

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<picar_depth::DepthNode>());
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("depth_node"), "Abbruch: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
