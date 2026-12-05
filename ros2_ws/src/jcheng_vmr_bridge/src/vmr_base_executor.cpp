// Gated VMR base velocity executor.
//
// Consumes the system-gated base velocity on /jcheng/base/exec and calls the
// VMR SDK velocity API only when `enabled` is true. The node is disabled by
// default and every launch file keeps it disabled unless an operator says
// otherwise. It adds its own bound + deadman on top of the system authority:
//   - non-finite / over-limit / wrong-frame commands are rejected and stop;
//   - no command for `deadman_ms` -> zero twist + disable the SDK velocity
//     session;
//   - shutdown -> zero twist + disable;
//   - `enabled=false` -> VMR_init only; no speed-factor change, no twist.
//
// It does not validate the system lease. That is `jcheng_base`'s job; this
// node is the last-mile executor and trusts its scoped input topic.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

#include "VmrDefine.h"
#include "VmrSDKApi.h"

#include "jcheng_vmr_bridge/twist_guard.hpp"

namespace {

using namespace std::chrono_literals;

VmrTwistInfo toVmr(const jcheng_vmr_bridge::Twist& twist) {
    VmrTwistInfo out{};
    out.linear.x = twist.linear_x;
    out.linear.y = twist.linear_y;
    out.angular.z = twist.angular_z;
    return out;
}

}  // namespace

class VmrBaseExecutor : public rclcpp::Node {
   public:
    VmrBaseExecutor()
        : Node("vmr_base_executor"),
          guard_(
              jcheng_vmr_bridge::TwistLimits{
                  declare_parameter<double>("max_linear_mps", 0.10),
                  declare_parameter<double>("max_angular_rps", 0.30)},
              std::chrono::milliseconds(
                  declare_parameter<int>("deadman_ms", 300))) {
        enabled_ = declare_parameter<bool>("enabled", false);
        ip_ = declare_parameter<std::string>("ip", "10.51.129.34");
        port_ = declare_parameter<int>("port", 9000);
        exec_topic_ =
            declare_parameter<std::string>("exec_topic", "/jcheng/base/exec");
        expected_frame_ =
            declare_parameter<std::string>("expected_frame", "base_link");
        speed_factor_ = declare_parameter<double>("speed_factor", 0.2);
        require_control_id_ =
            declare_parameter<bool>("require_nonempty_control_id", false);
        const double rate_hz = declare_parameter<double>("command_rate_hz", 20.0);
        if (!(rate_hz > 0.0)) {
            throw std::invalid_argument("command_rate_hz must be positive");
        }
        log_path_ = declare_parameter<std::string>(
            "log_path", "/tmp/jcheng_vmr_base_executor.log");

        h_ = VMR_init(ip_.c_str(), port_, log_path_.c_str());
        if (h_ < 0) {
            throw std::runtime_error("VMR_init failed for " + ip_);
        }
        RCLCPP_INFO(get_logger(), "VMR connected: %s:%d handle=%d", ip_.c_str(),
                    port_, h_);
        if (!enabled_) {
            RCLCPP_WARN(get_logger(),
                        "vmr_base_executor is DISABLED (enabled=false): no "
                        "twist or speed-factor call will be made");
        }

        sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            exec_topic_, rclcpp::QoS(10),
            [this](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                onTwist(*msg);
            });
        const auto period =
            std::chrono::duration<double>(1.0 / rate_hz);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            [this]() { tick(); });
    }

    ~VmrBaseExecutor() override {
        stop();
        if (h_ >= 0) {
            VMR_Handle_Destroy(h_);
            h_ = -1;
        }
    }

   private:
    bool prepare() {
        if (prepared_) {
            return true;
        }
        const int rc = VMR_setSpeedFactor(h_, speed_factor_);
        if (rc != 0) {
            RCLCPP_ERROR(get_logger(), "VMR_setSpeedFactor(%.2f) failed: %d",
                         speed_factor_, rc);
            return false;
        }
        prepared_ = true;
        RCLCPP_INFO(get_logger(), "VMR speed factor set to %.2f", speed_factor_);
        return true;
    }

    bool enableVelocity() {
        if (fault_ || !prepare()) {
            return false;
        }
        std::string control_id;
        try {
            control_id = VMR_enableSdkCtrlSpeed(h_, true);
        } catch (const std::exception& exc) {
            RCLCPP_ERROR(get_logger(), "VMR_enableSdkCtrlSpeed(true) threw: %s",
                         exc.what());
            fault_ = true;
            return false;
        }
        if (control_id.empty() && require_control_id_) {
            RCLCPP_ERROR(get_logger(),
                         "VMR_enableSdkCtrlSpeed returned an empty control id");
            fault_ = true;
            return false;
        }
        velocity_enabled_ = true;
        RCLCPP_INFO(get_logger(), "SDK velocity control enabled (id=%s)",
                    control_id.empty() ? "<empty>" : control_id.c_str());
        return true;
    }

    void onTwist(const geometry_msgs::msg::TwistStamped& msg) {
        if (!enabled_) {
            ++dropped_;
            return;
        }
        if (fault_) {
            return;
        }
        if (!expected_frame_.empty() && !msg.header.frame_id.empty() &&
            msg.header.frame_id != expected_frame_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "rejecting twist in frame %s (expected %s)",
                                 msg.header.frame_id.c_str(),
                                 expected_frame_.c_str());
            stop();
            return;
        }
        const jcheng_vmr_bridge::Twist raw{
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z};
        if (!guard_.accept(raw, std::chrono::steady_clock::now())) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "rejecting twist vx=%.3f vy=%.3f wz=%.3f (limit %.3f/%.3f)",
                raw.linear_x, raw.linear_y, raw.angular_z,
                guard_.limits().max_linear_mps,
                guard_.limits().max_angular_rps);
            stop();
            return;
        }
        ++accepted_;
    }

    void tick() {
        if (!enabled_ || fault_) {
            return;
        }
        jcheng_vmr_bridge::Twist out;
        if (guard_.sample(std::chrono::steady_clock::now(), &out)) {
            if (!velocity_enabled_ && !enableVelocity()) {
                return;
            }
            try {
                VMR_setRobotTwist(h_, toVmr(out));
                ++sent_;
            } catch (const std::exception& exc) {
                RCLCPP_ERROR(get_logger(), "VMR_setRobotTwist threw: %s",
                             exc.what());
                fault_ = true;
                stop();
            }
        } else if (velocity_enabled_) {
            RCLCPP_WARN(get_logger(),
                        "base command deadman expired: sending zero and "
                        "disabling SDK velocity control");
            stop();
        }
    }

    void stop() {
        guard_.reset();
        if (velocity_enabled_ && h_ >= 0) {
            try {
                VMR_setRobotTwist(h_, VmrTwistInfo{});
                (void)VMR_enableSdkCtrlSpeed(h_, false);
            } catch (const std::exception& exc) {
                RCLCPP_ERROR(get_logger(), "stop path threw: %s", exc.what());
            }
        }
        velocity_enabled_ = false;
    }

    jcheng_vmr_bridge::TwistGuard guard_;
    bool enabled_{false};
    bool prepared_{false};
    bool velocity_enabled_{false};
    bool fault_{false};
    bool require_control_id_{false};
    std::string ip_;
    int port_{9000};
    std::string exec_topic_;
    std::string expected_frame_;
    std::string log_path_;
    double speed_factor_{0.2};
    int h_{-1};
    std::uint64_t dropped_{0};
    std::uint64_t accepted_{0};
    std::uint64_t sent_{0};

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<VmrBaseExecutor>();
        rclcpp::spin(node);
    } catch (const std::exception& exc) {
        RCLCPP_FATAL(rclcpp::get_logger("vmr_base_executor"), "%s", exc.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
