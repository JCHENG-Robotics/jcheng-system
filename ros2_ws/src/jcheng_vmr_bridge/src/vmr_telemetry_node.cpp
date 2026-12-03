// Read-only VMR AMR chassis telemetry bridge.
//
// Publishes odometry, map pose, battery, exceptions and the chassis laser
// point cloud. It calls only the SDK telemetry surface:
//   VMR_init, VMR_Handle_Destroy, VMR_register{Odom,Location,Laser,Battery,
//   Exception}Callback.
// It never calls a motion or task API (no setRobotTwist, moveTasks,
// moveRelative, rotateInPlace, enableSdkCtrlSpeed, setMaxSpeed, setSpeedFactor).
// Motion authority stays in the system layer.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "VmrDefine.h"
#include "VmrSDKApi.h"

namespace {

using namespace std::chrono_literals;

struct Snapshot {
    bool has_odom{false};
    bool has_location{false};
    bool has_battery{false};
    bool has_exceptions{false};
    bool has_scan{false};
    VmrOdomInfo odom{};
    VmrLocationInfo location{};
    VmrBatteryInfo battery{};
    VmrRobotException exceptions{};
    VmrLaserScan scan{};
    std::uint64_t scan_seq{0};
    std::chrono::steady_clock::time_point odom_rx{};
    std::chrono::steady_clock::time_point loc_rx{};
    std::chrono::steady_clock::time_point scan_rx{};
    std::int64_t odom_offset_ns{0};
    std::int64_t loc_offset_ns{0};
    std::int64_t scan_offset_ns{0};
};

// The chassis stamps are 30-40 s behind the host clock on the 2026-12-03
// site, so they are unusable as ROS stamps. Publish at receipt and expose the
// measured offset instead of hiding it.
std::int64_t sdkOffsetNs(std::uint64_t stamp_ns) {
    if (stamp_ns == 0) {
        return 0;
    }
    const auto host_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();
    return host_ns - static_cast<std::int64_t>(stamp_ns);
}

std::int8_t mapPowerStatus(std::int8_t sdk_status) {
    // SDK: 0 unknown, 1 charging, 2 discharging. Observably 4 = full/not
    // charging. Map to sensor_msgs/BatteryState constants.
    switch (sdk_status) {
        case 1:
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
        case 2:
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
        case 3:
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
        case 4:
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL;
        default:
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
    }
}

}  // namespace

class VmrTelemetry : public rclcpp::Node {
   public:
    VmrTelemetry() : Node("vmr_telemetry") {
        ip_ = declare_parameter<std::string>("ip", "10.51.129.34");
        port_ = declare_parameter<int>("port", 9000);
        publish_hz_ = declare_parameter<double>("publish_hz", 20.0);
        odom_timeout_ms_ =
            declare_parameter<int>("odom_timeout_ms", 500);
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        publish_points_ = declare_parameter<bool>("publish_points", true);
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        publish_map_odom_ =
            declare_parameter<bool>("publish_map_odom", false);
        battery_hz_ = declare_parameter<double>("battery_hz", 1.0);
        diag_hz_ = declare_parameter<double>("diag_hz", 1.0);

        const std::string home =
            std::getenv("HOME") ? std::getenv("HOME") : "/tmp";
        log_path_ = declare_parameter<std::string>(
            "log_path", home + "/ckw/logs/vmr_telemetry.log");
        std::error_code ec;
        std::filesystem::create_directories(
            std::filesystem::path(log_path_).parent_path(), ec);

        g_self = this;
        h_ = VMR_init(ip_.c_str(), port_, log_path_.c_str());
        if (h_ < 0) {
            g_self = nullptr;
            throw std::runtime_error("VMR_init failed for " + ip_);
        }
        RCLCPP_INFO(get_logger(), "VMR connected: %s:%d handle=%d",
                    ip_.c_str(), port_, h_);

        VMR_registerOdomCallback(h_, &VmrTelemetry::onOdomStatic);
        VMR_registerLocationCallback(h_, &VmrTelemetry::onLocationStatic);
        VMR_registerLaserCallback(h_, &VmrTelemetry::onLaserStatic);
        VMR_registerBatteryCallback(h_, &VmrTelemetry::onBatteryStatic);
        VMR_registerExceptionCallback(h_, &VmrTelemetry::onExceptionStatic);

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/jcheng/chassis/odom", rclcpp::SensorDataQoS());
        pose_pub_ =
            create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/jcheng/chassis/pose", 10);
        battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>(
            "/jcheng/chassis/battery", 10);
        diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            "/jcheng/chassis/diagnostics", 10);
        points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/jcheng/chassis/points", rclcpp::SensorDataQoS());
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        const auto period = std::chrono::duration<double>(1.0 / publish_hz_);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            [this]() { tick(); });
    }

    ~VmrTelemetry() override {
        if (h_ >= 0) {
            VMR_Handle_Destroy(h_);
            h_ = -1;
        }
        g_self = nullptr;
    }

   private:
    static void onOdomStatic(const VmrOdomInfo& v) {
        if (g_self) g_self->onOdom(v);
    }
    static void onLocationStatic(const VmrLocationInfo& v) {
        if (g_self) g_self->onLocation(v);
    }
    static void onLaserStatic(const VmrLaserScan& v) {
        if (g_self) g_self->onLaser(v);
    }
    static void onBatteryStatic(const VmrBatteryInfo& v) {
        if (g_self) g_self->onBattery(v);
    }
    static void onExceptionStatic(const VmrRobotException& v) {
        if (g_self) g_self->onException(v);
    }

    void onOdom(const VmrOdomInfo& v) {
        std::lock_guard<std::mutex> lock(mutex_);
        snap_.odom = v;
        snap_.has_odom = true;
        snap_.odom_rx = std::chrono::steady_clock::now();
        snap_.odom_offset_ns = sdkOffsetNs(v.timestamp_ns);
    }
    void onLocation(const VmrLocationInfo& v) {
        std::lock_guard<std::mutex> lock(mutex_);
        snap_.location = v;
        snap_.has_location = true;
        snap_.loc_rx = std::chrono::steady_clock::now();
        snap_.loc_offset_ns = sdkOffsetNs(v.timestamp_ns);
    }
    void onLaser(const VmrLaserScan& v) {
        std::lock_guard<std::mutex> lock(mutex_);
        snap_.scan = v;
        snap_.has_scan = true;
        ++snap_.scan_seq;
        snap_.scan_rx = std::chrono::steady_clock::now();
        snap_.scan_offset_ns = sdkOffsetNs(v.timestamp_ns);
    }
    void onBattery(const VmrBatteryInfo& v) {
        std::lock_guard<std::mutex> lock(mutex_);
        snap_.battery = v;
        snap_.has_battery = true;
    }
    void onException(const VmrRobotException& v) {
        std::lock_guard<std::mutex> lock(mutex_);
        snap_.exceptions = v;
        snap_.has_exceptions = true;
    }

    void tick() {
        Snapshot s;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            s = snap_;
        }
        const auto now = this->now();
        const auto steady_now = std::chrono::steady_clock::now();

        if (s.has_odom) {
            const double age_s =
                std::chrono::duration<double>(steady_now - s.odom_rx).count();
            if (age_s <= odom_timeout_ms_ / 1000.0) {
                publishOdom(s.odom, now);
            } else {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "chassis odom stale: %.0f ms",
                                     age_s * 1000.0);
            }
        }

        if (s.has_location) {
            publishPose(s.location, now);
        }

        if (s.has_battery &&
            steady_now - last_battery_ >=
                std::chrono::duration<double>(1.0 / battery_hz_)) {
            publishBattery(s.battery, now);
            last_battery_ = steady_now;
        }

        if (s.has_exceptions &&
            steady_now - last_diag_ >=
                std::chrono::duration<double>(1.0 / diag_hz_)) {
            publishDiagnostics(s);
            last_diag_ = steady_now;
        }

        if (publish_tf_ && publish_map_odom_ && s.has_odom &&
            s.has_location &&
            s.location.status == 0) {
            const double odom_age_s =
                std::chrono::duration<double>(steady_now - s.odom_rx).count();
            const double loc_age_s =
                std::chrono::duration<double>(steady_now - s.loc_rx).count();
            if (odom_age_s <= odom_timeout_ms_ / 1000.0 &&
                loc_age_s <= odom_timeout_ms_ / 1000.0) {
                publishMapOdom(s.location, s.odom, now);
            }
        }

        if (publish_points_ && s.has_scan && s.scan_seq != last_scan_seq_) {
            publishPoints(s.scan, now);
            last_scan_seq_ = s.scan_seq;
        }
    }

    void publishOdom(const VmrOdomInfo& o, const rclcpp::Time& stamp) {
        nav_msgs::msg::Odometry msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = odom_frame_;
        msg.child_frame_id = base_frame_;
        msg.pose.pose.position.x = o.x;
        msg.pose.pose.position.y = o.y;
        msg.pose.pose.orientation.z = std::sin(o.theta * 0.5);
        msg.pose.pose.orientation.w = std::cos(o.theta * 0.5);
        msg.twist.twist.linear.x = o.vx;
        msg.twist.twist.linear.y = o.vy;
        msg.twist.twist.angular.z = o.w;
        odom_pub_->publish(msg);

        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = odom_frame_;
        tf.child_frame_id = base_frame_;
        tf.transform.translation.x = o.x;
        tf.transform.translation.y = o.y;
        tf.transform.rotation.z = msg.pose.pose.orientation.z;
        tf.transform.rotation.w = msg.pose.pose.orientation.w;
        if (publish_tf_) {
            tf_broadcaster_->sendTransform(tf);
        }
    }

    void publishPose(const VmrLocationInfo& l, const rclcpp::Time& stamp) {
        geometry_msgs::msg::PoseWithCovarianceStamped msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = map_frame_;
        msg.pose.pose.position.x = l.x;
        msg.pose.pose.position.y = l.y;
        msg.pose.pose.orientation.z = std::sin(l.theta * 0.5);
        msg.pose.pose.orientation.w = std::cos(l.theta * 0.5);
        pose_pub_->publish(msg);
    }

    // Compose the chassis map pose with the chassis odometry to expose
    // map -> odom. This is derived, not a new measurement: it is only
    // published when localization status is Normal and both streams are
    // fresh. Do not enable it while another node (e.g. jcheng-mobile ICP
    // odometry) also publishes map -> odom.
    void publishMapOdom(const VmrLocationInfo& loc, const VmrOdomInfo& odom,
                        const rclcpp::Time& stamp) {
        const double c = std::cos(loc.theta);
        const double s = std::sin(loc.theta);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = map_frame_;
        tf.child_frame_id = odom_frame_;
        tf.transform.translation.x = loc.x - (c * odom.x - s * odom.y);
        tf.transform.translation.y = loc.y - (s * odom.x + c * odom.y);
        constexpr double kPi = 3.14159265358979323846;
        double dtheta = loc.theta - odom.theta;
        while (dtheta > kPi) dtheta -= 2.0 * kPi;
        while (dtheta < -kPi) dtheta += 2.0 * kPi;
        tf.transform.rotation.z = std::sin(dtheta * 0.5);
        tf.transform.rotation.w = std::cos(dtheta * 0.5);
        tf_broadcaster_->sendTransform(tf);
    }

    void publishBattery(const VmrBatteryInfo& b, const rclcpp::Time& stamp) {
        sensor_msgs::msg::BatteryState msg;
        msg.header.stamp = stamp;
        msg.voltage = b.voltage;
        msg.current = b.current;
        msg.charge = b.charge;
        msg.capacity = b.capacity;
        msg.design_capacity = b.design_capacity;
        msg.percentage = b.percentage;
        msg.power_supply_status = mapPowerStatus(b.power_supply_status);
        msg.present = true;
        msg.serial_number = b.serial_number;
        battery_pub_->publish(msg);
    }

    void publishDiagnostics(const Snapshot& s) {
        diagnostic_msgs::msg::DiagnosticArray arr;
        arr.header.stamp = this->now();

        diagnostic_msgs::msg::DiagnosticStatus chassis;
        chassis.name = "vmr_chassis";
        chassis.hardware_id = "vmr";
        int active = 0;
        for (const auto& e : s.exceptions.exceptions) {
            if (e.code == 0) continue;
            ++active;
            diagnostic_msgs::msg::KeyValue kv;
            kv.key = "active_" + std::to_string(active);
            kv.value = "module=" + std::to_string(e.module) +
                       " code=" + std::to_string(e.code);
            chassis.values.push_back(kv);
        }
        chassis.level = active > 0
                            ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                            : diagnostic_msgs::msg::DiagnosticStatus::OK;
        chassis.message = "active=" + std::to_string(active) +
                          " total=" +
                          std::to_string(s.exceptions.exceptions.size());
        arr.status.push_back(chassis);

        if (s.has_location) {
            diagnostic_msgs::msg::DiagnosticStatus loc;
            loc.name = "vmr_localization";
            loc.hardware_id = "vmr";
            loc.level = s.location.status == 0
                            ? diagnostic_msgs::msg::DiagnosticStatus::OK
                            : diagnostic_msgs::msg::DiagnosticStatus::WARN;
            loc.message = "status=" + std::to_string(s.location.status);
            auto add = [&loc](const std::string& k, double v) {
                diagnostic_msgs::msg::KeyValue kv;
                kv.key = k;
                kv.value = std::to_string(v);
                loc.values.push_back(kv);
            };
            add("x", s.location.x);
            add("y", s.location.y);
            add("theta", s.location.theta);
            add("confidence", s.location.confidence);
            arr.status.push_back(loc);
        }

        diagnostic_msgs::msg::DiagnosticStatus clock;
        clock.name = "vmr_clock";
        clock.hardware_id = "vmr";
        clock.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        clock.message = "sdk stamp offsets (host - sdk)";
        auto add_ms = [&clock](const std::string& k, std::int64_t ns) {
            diagnostic_msgs::msg::KeyValue kv;
            kv.key = k;
            kv.value = std::to_string(static_cast<double>(ns) / 1e6);
            clock.values.push_back(kv);
        };
        add_ms("odom_offset_ms", s.odom_offset_ns);
        add_ms("loc_offset_ms", s.loc_offset_ns);
        add_ms("scan_offset_ms", s.scan_offset_ns);
        arr.status.push_back(clock);

        diag_pub_->publish(arr);
    }

    void publishPoints(const VmrLaserScan& scan, const rclcpp::Time& stamp) {
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = base_frame_;
        msg.height = 1;
        msg.width = static_cast<std::uint32_t>(scan.laser_scan.size());
        msg.is_bigendian = false;
        msg.is_dense = true;
        msg.point_step = 12;
        msg.row_step = msg.point_step * msg.width;
        msg.fields.resize(3);
        const char* names[3] = {"x", "y", "z"};
        for (std::size_t i = 0; i < 3; ++i) {
            msg.fields[i].name = names[i];
            msg.fields[i].offset = static_cast<std::uint32_t>(i * 4);
            msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
            msg.fields[i].count = 1;
        }
        msg.data.resize(msg.row_step);
        for (std::size_t i = 0; i < scan.laser_scan.size(); ++i) {
            const float xyz[3] = {scan.laser_scan[i].x, scan.laser_scan[i].y,
                                  scan.laser_scan[i].z};
            std::memcpy(msg.data.data() + i * 12, xyz, sizeof(xyz));
        }
        points_pub_->publish(msg);
    }

    static VmrTelemetry* g_self;

    std::string ip_;
    int port_{9000};
    double publish_hz_{20.0};
    int odom_timeout_ms_{500};
    std::string odom_frame_;
    std::string base_frame_;
    std::string map_frame_;
    bool publish_points_{true};
    bool publish_tf_{true};
    bool publish_map_odom_{false};
    double battery_hz_{1.0};
    double diag_hz_{1.0};
    std::string log_path_;

    int h_{-1};
    std::mutex mutex_;
    Snapshot snap_;
    std::uint64_t last_scan_seq_{0};
    std::chrono::steady_clock::time_point last_battery_{};
    std::chrono::steady_clock::time_point last_diag_{};

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
        pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
        diag_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
};

VmrTelemetry* VmrTelemetry::g_self = nullptr;

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<VmrTelemetry>();
        rclcpp::spin(node);
    } catch (const std::exception& exc) {
        RCLCPP_FATAL(rclcpp::get_logger("vmr_telemetry"), "%s", exc.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
