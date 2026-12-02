#include "picar_abs/abs_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace picar_abs {

namespace {
constexpr double kRefRadiusM      = 0.040; // Referenz-Radradius [m] (picar.urdf)
constexpr double kWheelbaseM      = 0.140; // Radstand [m] (picar.urdf)
constexpr double kMaxWheelOmega   = 25.0;  // Max. Raddrehzahl [rad/s] (~1.0 m/s bei R=0.04m)
constexpr double kTargetDecelMps2 = 3.5;   // Zielverzoegerung [m/s^2]
constexpr double kStopSpeedMps    = 0.05;  // Stillstandsgrenze [m/s]
constexpr double kSpeedTauS       = 0.25;  // Motor-Anlaufzeitkonstante [s]
constexpr double kReleaseS        = 0.03;  // Kurzes Loesen bei echtem Schlupf/Ausbrechen [s]
constexpr double kBrakeHoldS      = 0.08;  // Entprellung gegen kurze Bluetooth-Aussetzer [s]
constexpr double kDropRatio       = 0.45;  // Starker ploetzlicher Einbruch < 45% Peak -> Blockieren
constexpr double kCoastSentinel   = 0.02;  // ABS-Freilauf: H-Bruecke Coast, blockt aber /cmd_vel
}  // namespace

AbsNode::AbsNode(const rclcpp::NodeOptions &options) : Node("abs_node", options)
{
    brake_btn_    = declare_parameter<int>("brake_button", brake_btn_);
    wheel_radius_ = std::max(0.01, declare_parameter<double>("wheel_radius", wheel_radius_));
    max_speed_    = std::max(0.1, declare_parameter<double>("max_speed", max_speed_));
    yaw_limit_    = std::max(0.1, declare_parameter<double>("yaw_limit", yaw_limit_));

    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_raw", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
            t_cmd_ = now();
            if (braking() || active_) {
                last_cmd_.linear.x = 0.0;
                last_cmd_.angular.z = m->angular.z;  // Lenkwinkel fuer Gierraten-Check behalten
                return;
            }
            last_cmd_ = *m;
            pub_cmd_->publish(*m);
        });
    sub_joy_ = create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10, [this](sensor_msgs::msg::Joy::SharedPtr m) {
            if (brake_btn_ < 0 || static_cast<size_t>(brake_btn_) >= m->buttons.size()) return;
            const bool prev = braking();
            joy_brake_ = (m->buttons[static_cast<size_t>(brake_btn_)] != 0);
            if (joy_brake_) t_brake_on_ = now();
            if (!prev && braking()) step();
        });
    sub_brake_ = create_subscription<std_msgs::msg::Bool>(
        "picar/brake", 10, [this](std_msgs::msg::Bool::SharedPtr m) {
            const bool prev = braking();
            topic_brake_ = m->data;
            if (topic_brake_) t_brake_on_ = now();
            if (!prev && braking()) step();
        });
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "picar/imu/data", 20, [this](sensor_msgs::msg::Imu::SharedPtr m) {
            // picar.urdf imu_joint (yaw=+pi/2): Vorwaertsbeschleunigung = -linear_acceleration.y
            const double ax = (m->header.frame_id == "base_link") ? m->linear_acceleration.x : -m->linear_acceleration.y;
            ax_ = 0.35 * ax + 0.65 * ax_;
            wz_ = 0.35 * m->angular_velocity.z + 0.65 * wz_;
            t_imu_ = now();
        });

    pub_cmd_   = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    pub_brake_ = create_publisher<std_msgs::msg::Float32>("picar/motor/brake", 10);
    pub_state_ = create_publisher<std_msgs::msg::String>("picar/abs/state", 10);

    t_step_ = now();
    timer_  = create_wall_timer(std::chrono::milliseconds(20), [this]() { step(); });
    RCLCPP_INFO(get_logger(), "AbsNode aktiv (Taste=%d, R=%.3fm)", brake_btn_, wheel_radius_);
}

void AbsNode::step()
{
    const auto t = now();
    const double dt = std::clamp((t - t_step_).seconds(), 0.001, 0.2);
    t_step_ = t;

    const bool cmd_ok = t_cmd_.nanoseconds() > 0 && (t - t_cmd_).seconds() <= 0.4;
    const bool imu_ok = t_imu_.nanoseconds() > 0 && (t - t_imu_).seconds() <= 0.3;
    const double radius_scale = wheel_radius_ / kRefRadiusM;  // Hebelarm-Skalierung (tau = F * R)
    const char *state_str = "INACTIVE";

    if (braking()) t_brake_on_ = t;
    const bool hold_brake = active_ && t_brake_on_.nanoseconds() > 0 &&
                            (t - t_brake_on_).seconds() < kBrakeHoldS;
    const bool want_brake = braking() || hold_brake;

    if (!want_brake) {
        if (active_) {
            active_ = releasing_ = false;
            brake_ = peak_alpha_ = 0.0;
            last_cmd_.linear.x = 0.0;  // Nie altes /cmd_vel nach dem Bremsen erneut feuern
            sendBrake(0.0);
        }
        const double u = cmd_ok ? std::clamp(last_cmd_.linear.x / max_speed_, -1.0, 1.0) : 0.0;
        wheel_omega_ += (dt / kSpeedTauS) * (u * kMaxWheelOmega - wheel_omega_);
    } else {
        if (!active_) {
            active_ = true;
            releasing_ = false;
            peak_alpha_ = 0.0;
            last_cmd_.linear.x = 0.0;
            const double v_est = wheel_omega_ * wheel_radius_;
            dir_ = (std::abs(v_est) > kStopSpeedMps) ? (v_est > 0.0 ? 1 : -1) : 0;
            // Sofort volle Kurzschlussbremse (bei R=0.04m: 1.0), kleineres Rad sanfter gegen Blockieren
            brake_ = (dir_ == 0) ? 1.0 : std::clamp(1.0 * radius_scale, 0.55, 1.0);
        }

        // Rad-Winkelverzoegerung alpha = a_brems / R [rad/s^2] und Geschwindigkeit v = |omega| * R
        const double decel = imu_ok ? std::max(0.0, -dir_ * ax_) : 2.5;
        const double alpha = decel / wheel_radius_;
        const double omega_abs = std::max(0.0, std::abs(wheel_omega_) - alpha * dt);
        const double v_abs = omega_abs * wheel_radius_;
        wheel_omega_ = dir_ * omega_abs;

        if (dir_ == 0 || v_abs <= kStopSpeedMps) {
            wheel_omega_ = 0.0;
            brake_ = 1.0;
            releasing_ = false;
            state_str = "HOLD";
        } else {
            const double steer = cmd_ok ? std::clamp(last_cmd_.angular.z, -1.0, 1.0) : 0.0;
            const double wz_exp = dir_ * (v_abs / kWheelbaseM) * std::tan(steer * 0.38);
            const bool yaw_slip = imu_ok && std::abs(wz_ - wz_exp) > yaw_limit_;
            const double alpha_min = 2.5 / wheel_radius_;

            if (releasing_) {
                if (yaw_slip) brake_ = kCoastSentinel;
                if ((t - t_release_).seconds() >= kReleaseS && !yaw_slip) {
                    releasing_ = false;
                    peak_alpha_ = 0.0;
                    brake_ = std::max(std::clamp(0.75 * radius_scale, 0.45, 0.90), brake_);
                }
                state_str = "RELEASE";
            } else {
                // Peak langsam abklingen lassen, damit abfallende Back-EMF kein falsches Blockieren ausloest
                if (imu_ok) peak_alpha_ = std::max(peak_alpha_ * std::max(0.0, 1.0 - 2.5 * dt), alpha);
                const bool lock_slip = imu_ok && peak_alpha_ >= alpha_min && alpha < kDropRatio * peak_alpha_;

                if (yaw_slip || lock_slip) {
                    releasing_ = true;
                    t_release_ = t;
                    peak_alpha_ = 0.0;
                    brake_ = yaw_slip ? kCoastSentinel : std::max(0.55, brake_ * 0.65);
                    state_str = "RELEASE";
                } else {
                    const double err = (kTargetDecelMps2 - decel) / kTargetDecelMps2;
                    brake_ = std::clamp(brake_ + (2.5 + 1.5 * std::max(0.0, err)) * radius_scale * dt, 0.0, 1.0);
                    state_str = "BRAKE";
                }
            }
        }
        sendBrake(brake_);
    }

    std_msgs::msg::String s;
    s.data = state_str;
    pub_state_->publish(s);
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
