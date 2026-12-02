// R3c — thin rclcpp lifecycle node around the ROS-free ExecutorCore.
//
// It owns no lease, safety latch, admission or terminal result. It accepts a
// plan that the Python control plane has already admitted, executes it, and
// reports progress/faults. In this iteration the backend is a fake: there is
// no vendor SDK, CAN or hardware. `measured_q` in the report is the last
// commanded position with quality=0 (unknown), not a measurement.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "jcheng_rt_executor/backend.hpp"
#include "jcheng_rt_executor/executor_core.hpp"
#include "jcheng_rt_executor/feedback_watchdog.hpp"
#include "jcheng_rt_executor/limit_envelope.hpp"
#include "jcheng_rt_executor_msgs/msg/execution_plan.hpp"
#include "jcheng_rt_executor_msgs/msg/execution_report.hpp"
#include "jcheng_rt_executor_msgs/msg/heartbeat.hpp"
#include "jcheng_rt_executor_msgs/msg/hold_command.hpp"
#include "jcheng_rt_executor_msgs/msg/joint_feedback.hpp"

namespace {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using jcheng_rt_executor::Backend;
using jcheng_rt_executor::BackendState;
using jcheng_rt_executor::Command;
using jcheng_rt_executor::ExecutorCore;
using jcheng_rt_executor::FeedbackWatchdog;
using jcheng_rt_executor::Joints;
using jcheng_rt_executor::kZeroJoints;
using jcheng_rt_executor::Limits;
using jcheng_rt_executor::Segment;
using jcheng_rt_executor::validate_plan;
using Plan = jcheng_rt_executor_msgs::msg::ExecutionPlan;
using Report = jcheng_rt_executor_msgs::msg::ExecutionReport;
using Heartbeat = jcheng_rt_executor_msgs::msg::Heartbeat;
using Hold = jcheng_rt_executor_msgs::msg::HoldCommand;
using Feedback = jcheng_rt_executor_msgs::msg::JointFeedback;

constexpr std::int64_t kCycleNs = 1'000'000;  // 1 kHz
constexpr int kMaxDebtCycles = 4;

class ExecutorNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  ExecutorNode() : rclcpp_lifecycle::LifecycleNode("jcheng_rt_executor") {
    declare_parameter<bool>("require_feedback", false);
    declare_parameter<int>("feedback_timeout_ms", 20);
    declare_parameter<int>("report_divider", 10);
    declare_parameter<int>("heartbeat_divider", 100);
    declare_parameter<std::string>("backend", "fake");
    declare_parameter<std::vector<double>>("q_min", std::vector<double>{});
    declare_parameter<std::vector<double>>("q_max", std::vector<double>{});
    declare_parameter<double>("v_max", 0.0);
    declare_parameter<double>("a_max", 0.0);

    plan_sub_ = create_subscription<Plan>(
        "~/plan", rclcpp::QoS(10).reliable(),
        [this](Plan::SharedPtr msg) { on_plan(std::move(msg)); });
    hold_sub_ = create_subscription<Hold>(
        "~/hold", rclcpp::QoS(10).reliable(),
        [this](Hold::SharedPtr msg) { on_hold(std::move(msg)); });
    feedback_sub_ = create_subscription<Feedback>(
        "~/feedback", rclcpp::QoS(10).best_effort(),
        [this](Feedback::SharedPtr msg) { on_feedback(std::move(msg)); });

    report_pub_ = create_publisher<Report>("~/report", rclcpp::QoS(10).reliable());
    heartbeat_pub_ =
        create_publisher<Heartbeat>("~/heartbeat", rclcpp::QoS(10).best_effort());
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    const auto backend_name = get_parameter("backend").as_string();
    if (backend_name == "fake") {
      backend_ = jcheng_rt_executor::make_fake_backend();
    } else {
      RCLCPP_ERROR(get_logger(), "unsupported backend '%s'; only 'fake' is built",
                   backend_name.c_str());
      return CallbackReturn::FAILURE;
    }
    backend_state_ = {};

    require_feedback_ = get_parameter("require_feedback").as_bool();
    report_divider_ = std::max(1, static_cast<int>(get_parameter("report_divider").as_int()));
    heartbeat_divider_ =
        std::max(1, static_cast<int>(get_parameter("heartbeat_divider").as_int()));
    const auto timeout_ms = std::max(1, static_cast<int>(get_parameter("feedback_timeout_ms").as_int()));
    watchdog_ = FeedbackWatchdog(static_cast<std::int64_t>(timeout_ms) * 1'000'000);
    core_ = ExecutorCore(kCycleNs, kMaxDebtCycles);

    const auto q_min = get_parameter("q_min").as_double_array();
    const auto q_max = get_parameter("q_max").as_double_array();
    const auto v_max = get_parameter("v_max").as_double();
    const auto a_max = get_parameter("a_max").as_double();
    const bool any_limit = !q_min.empty() || !q_max.empty() || v_max > 0.0 || a_max > 0.0;
    if (any_limit) {
      if (q_min.size() != 7 || q_max.size() != 7 || v_max <= 0.0 || a_max <= 0.0) {
        RCLCPP_ERROR(get_logger(),
                     "partial limit envelope: need 7 q_min, 7 q_max, v_max>0 and a_max>0");
        return CallbackReturn::FAILURE;
      }
      limits_ = Limits{};
      limits_.enabled = true;
      for (std::size_t i = 0; i < 7; ++i) {
        if (q_min[i] >= q_max[i]) {
          RCLCPP_ERROR(get_logger(), "limit envelope q_min[%zu] >= q_max[%zu]", i, i);
          return CallbackReturn::FAILURE;
        }
        limits_.q_min[i] = q_min[i];
        limits_.q_max[i] = q_max[i];
      }
      limits_.v_max = v_max;
      limits_.a_max = a_max;
      RCLCPP_INFO(get_logger(), "limit envelope enabled");
    } else {
      limits_ = Limits{};
    }

    RCLCPP_INFO(get_logger(), "configured: require_feedback=%s timeout=%d ms",
                require_feedback_ ? "true" : "false", timeout_ms);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    fault_ = false;
    last_tick_ns_.reset();
    max_gap_us_ = 0;
    callback_count_ = 0;
    report_counter_ = 0;
    heartbeat_counter_ = 0;

    std::string error;
    if (!backend_ || !backend_->connect(&error) || !backend_->start(&error)) {
      RCLCPP_ERROR(get_logger(), "backend start failed: %s", error.c_str());
      fault_ = true;
      return CallbackReturn::FAILURE;
    }

    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "active: 1 kHz wall timer (fake backend, no SDK)");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    if (timer_) {
      timer_->cancel();
      timer_.reset();
    }
    if (backend_) {
      std::string error;
      backend_->hold(&error);
      backend_->stop();
    }
    core_.hold(core_.epoch() + 1);
    publish_report(Report::STATE_HOLD);
    RCLCPP_INFO(get_logger(), "deactivated: held at epoch %lu",
                static_cast<unsigned long>(core_.hold_epoch()));
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override {
    timer_.reset();
    if (backend_) {
      backend_->disconnect();
      backend_.reset();
    }
    backend_state_ = {};
    core_ = ExecutorCore(kCycleNs, kMaxDebtCycles);
    watchdog_.reset();
    fault_ = false;
    active_plan_id_.clear();
    return CallbackReturn::SUCCESS;
  }

 private:
  void on_plan(Plan::SharedPtr msg) {
    if (msg->segments.empty()) {
      reject_plan("empty plan");
      return;
    }
    std::vector<Segment> segments;
    segments.reserve(msg->segments.size());
    for (const auto& in : msg->segments) {
      Segment s;
      s.t0_ns = static_cast<std::int64_t>(msg->start_time_ns + in.t0_ns);
      s.t1_ns = static_cast<std::int64_t>(msg->start_time_ns + in.t1_ns);
      if (s.t1_ns <= s.t0_ns) {
        reject_plan("non-increasing segment time");
        return;
      }
      s.q0 = in.q0;
      s.q1 = in.q1;
      s.v0 = in.v0;
      s.v1 = in.v1;
      s.a0 = in.a0;
      s.a1 = in.a1;
      segments.push_back(s);
    }
    const auto validation = validate_plan(segments, limits_);
    if (!validation.ok) {
      reject_plan(validation.reason);
      return;
    }
    if (!core_.submit(msg->executor_epoch, segments, true)) {
      reject_plan("stale epoch or rejected plan");
      return;
    }
    active_plan_id_ = msg->plan_id;
    fault_ = false;
    RCLCPP_INFO(get_logger(), "plan %s epoch %lu: %zu segments",
                active_plan_id_.c_str(),
                static_cast<unsigned long>(msg->executor_epoch), segments.size());
    publish_report(state());
  }

  void on_hold(Hold::SharedPtr msg) {
    if (!core_.hold(msg->executor_epoch)) {
      fault_ = true;
      RCLCPP_WARN(get_logger(), "hold rejected: epoch %lu is not newer than %lu",
                  static_cast<unsigned long>(msg->executor_epoch),
                  static_cast<unsigned long>(core_.epoch()));
    } else {
      RCLCPP_INFO(get_logger(), "hold applied: epoch %lu",
                  static_cast<unsigned long>(msg->executor_epoch));
    }
    publish_report(state());
  }

  void on_feedback(Feedback::SharedPtr msg) {
    if (msg->stamp_ns == 0) {
      // No new sample: the publisher must not restamp a cached value with the
      // receiver clock. Leaving the watchdog untouched lets it expire.
      return;
    }
    watchdog_.on_feedback(static_cast<std::int64_t>(msg->stamp_ns));
  }

  void tick() {
    const std::int64_t now_ns = steady_now_ns();
    if (last_tick_ns_.has_value()) {
      const std::int64_t gap = now_ns - *last_tick_ns_;
      if (gap > 0) {
        max_gap_us_ = std::max(max_gap_us_, static_cast<std::uint32_t>(gap / 1000));
      }
    }
    last_tick_ns_ = now_ns;
    ++callback_count_;

    if (require_feedback_ && !fault_ && watchdog_.expired(now_ns)) {
      fault_ = true;
      core_.hold(core_.epoch() + 1);
      if (backend_) {
        std::string error;
        backend_->hold(&error);
      }
      RCLCPP_ERROR(get_logger(), "feedback watchdog expired; HOLD at epoch %lu",
                   static_cast<unsigned long>(core_.hold_epoch()));
      publish_report(Report::STATE_FAULT);
      return;
    }

    const Command command = core_.tick(now_ns);
    if (backend_) {
      std::string error;
      if (!backend_->push(command, &error)) {
        fault_ = true;
        core_.hold(core_.epoch() + 1);
        backend_->hold(&error);
        RCLCPP_ERROR(get_logger(), "backend push failed: %s", error.c_str());
        publish_report(Report::STATE_FAULT);
        return;
      }
      backend_state_ = backend_->state();
      if (!backend_->healthy()) {
        fault_ = true;
        core_.hold(core_.epoch() + 1);
        backend_->hold(&error);
        RCLCPP_ERROR(get_logger(), "backend unhealthy; HOLD at epoch %lu",
                     static_cast<unsigned long>(core_.hold_epoch()));
        publish_report(Report::STATE_FAULT);
        return;
      }
    }

    if (++report_counter_ >= report_divider_) {
      report_counter_ = 0;
      publish_report(state());
    }
    if (++heartbeat_counter_ >= heartbeat_divider_) {
      heartbeat_counter_ = 0;
      Heartbeat hb;
      hb.header.stamp = now();
      hb.executor_epoch = core_.epoch();
      hb.now_ns = static_cast<std::uint64_t>(now_ns);
      hb.rt_max_gap_us = max_gap_us_;
      hb.rt_callback_count =
          static_cast<std::uint32_t>(std::min<std::uint64_t>(callback_count_, 0xFFFFFFFFULL));
      heartbeat_pub_->publish(hb);
    }
  }

  [[nodiscard]] std::uint8_t state() const {
    if (fault_) {
      return Report::STATE_FAULT;
    }
    if (core_.holding()) {
      return Report::STATE_HOLD;
    }
    if (core_.completed()) {
      return Report::STATE_IDLE;
    }
    if (core_.total() == 0) {
      return Report::STATE_IDLE;
    }
    return Report::STATE_EXECUTING;
  }

  void reject_plan(const char* reason) {
    fault_ = true;
    RCLCPP_ERROR(get_logger(), "plan rejected: %s", reason);
    publish_report(Report::STATE_FAULT);
  }

  void publish_report(std::uint8_t state_value) {
    Report r;
    r.header.stamp = now();
    r.plan_id = active_plan_id_;
    r.executor_epoch = core_.epoch();
    r.state = state_value;
    r.applied_segment = static_cast<std::uint32_t>(core_.index());
    r.applied_knot = static_cast<std::uint32_t>(core_.index());
    r.underrun = core_.underruns() > 0;
    r.completed = core_.completed();
    r.hold_applied_epoch = core_.hold_epoch();
    r.fault_code = fault_ ? 1 : 0;
    r.now_ns = static_cast<std::uint64_t>(steady_now_ns());
    if (backend_state_.connected) {
      r.measured_q = backend_state_.q;
      r.measured_v = backend_state_.v;
      r.measured_stamp_ns = static_cast<std::uint64_t>(backend_state_.stamp_ns);
      r.measured_quality = backend_state_.quality;
      r.measured_valid_mask = backend_state_.valid_mask;
    } else {
      r.measured_q = core_.last_command().q;
      r.measured_v = kZeroJoints;
      r.measured_stamp_ns = static_cast<std::uint64_t>(last_tick_ns_.value_or(0));
      // No backend measurement: quality 0 means "unknown", never "measured".
      r.measured_quality = 0;
      r.measured_valid_mask = 0;
    }
    report_pub_->publish(r);
  }

  static std::int64_t steady_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  ExecutorCore core_{kCycleNs, kMaxDebtCycles};
  std::unique_ptr<Backend> backend_;
  BackendState backend_state_{};
  Limits limits_{};
  FeedbackWatchdog watchdog_;
  bool require_feedback_{false};
  bool fault_{false};
  int report_divider_{10};
  int heartbeat_divider_{100};
  int report_counter_{0};
  int heartbeat_counter_{0};
  std::uint64_t callback_count_{0};
  std::uint32_t max_gap_us_{0};
  std::optional<std::int64_t> last_tick_ns_;
  std::string active_plan_id_;

  rclcpp::Subscription<Plan>::SharedPtr plan_sub_;
  rclcpp::Subscription<Hold>::SharedPtr hold_sub_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_sub_;
  rclcpp::Publisher<Report>::SharedPtr report_pub_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ExecutorNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
