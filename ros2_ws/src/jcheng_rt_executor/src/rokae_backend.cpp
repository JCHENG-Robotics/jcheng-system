#ifdef JCHENG_HAVE_ROKAE

#include "jcheng_rt_executor/rokae_backend.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <utility>
#include <vector>

#include <rokae/robot.h>

#include "jcheng_rt_executor/state_receive.hpp"

namespace jcheng_rt_executor {
namespace {

std::int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void set_error(std::string* error, const std::string& message) {
  if (error != nullptr) {
    *error = message;
  }
}

}  // namespace

struct RokaeBackend::Impl {
  std::string remote_ip;
  std::string local_ip;
  std::unique_ptr<rokae::ArRobot> robot;
  BackendState state{};
  StateReceiveTracker receive_tracker{};
  bool connected{false};
  std::string type;
  std::string version;
  std::string id;
  ImpedanceConfig impedance_config{};
  StartPlan impedance_plan{};
  bool impedance_configured{false};

  bool refresh(std::string* error) {
    if (!robot) {
      set_error(error, "ROKAE not connected");
      return false;
    }
    // D03: a read that reports no new payload must not advance the sample
    // stamp. The NRT calls below either return a fresh value or an error; an
    // error retains the last sample and counts as a miss until it goes stale.
    const auto now_ns = steady_now_ns();
    std::error_code ec;
    const auto q = robot->jointPos(ec);
    if (ec) {
      receive_tracker.observe(0, now_ns);
      set_error(error, "ROKAE jointPos: " + ec.message());
      return false;
    }
    const auto dq = robot->jointVel(ec);
    if (ec) {
      receive_tracker.observe(0, now_ns);
      set_error(error, "ROKAE jointVel: " + ec.message());
      return false;
    }
    const auto tau = robot->jointTorque(ec);
    if (ec) {
      receive_tracker.observe(0, now_ns);
      set_error(error, "ROKAE jointTorque: " + ec.message());
      return false;
    }
    if (q.size() != 7 || dq.size() != 7 || tau.size() != 7) {
      receive_tracker.observe(0, now_ns);
      set_error(error, "ROKAE NRT state is not 7-dimensional");
      return false;
    }
    for (std::size_t i = 0; i < 7; ++i) {
      state.q[i] = q[i];
      state.v[i] = dq[i];
      state.tau[i] = tau[i];
    }
    receive_tracker.observe(1, now_ns);
    state.stamp_ns = receive_tracker.last_sample_ns();
    state.quality = 1;  // measured NRT state
    state.valid_mask = 0x7F;
    state.connected = true;
    return true;
  }
};

RokaeBackend::RokaeBackend(std::string remote_ip, std::string local_ip)
    : impl_(std::make_unique<Impl>()) {
  impl_->remote_ip = std::move(remote_ip);
  impl_->local_ip = std::move(local_ip);
}

RokaeBackend::~RokaeBackend() {
  disconnect();
}

bool RokaeBackend::connect(std::string* error) {
  try {
    impl_->robot = std::make_unique<rokae::ArRobot>(impl_->remote_ip, impl_->local_ip);
    std::error_code ec;
    const auto info = impl_->robot->robotInfo(ec);
    if (ec) {
      impl_->robot.reset();
      set_error(error, "ROKAE robotInfo: " + ec.message());
      return false;
    }
    if (info.joint_num != 7) {
      impl_->robot.reset();
      set_error(error, "ROKAE robot is not 7-axis");
      return false;
    }
    impl_->type = info.type;
    impl_->version = info.version;
    impl_->id = info.id;
    impl_->connected = true;
    return impl_->refresh(error);
  } catch (const std::exception& exc) {
    impl_->robot.reset();
    impl_->connected = false;
    set_error(error, std::string("ROKAE connect exception: ") + exc.what());
    return false;
  }
}

void RokaeBackend::disconnect() {
  if (impl_ && impl_->robot) {
    std::error_code ec;
    impl_->robot->disconnectFromRobot(ec);
    impl_->robot.reset();
  }
  if (impl_) {
    impl_->connected = false;
    impl_->state.connected = false;
  }
}

bool RokaeBackend::start(std::string* error) {
  if (impl_ && impl_->impedance_configured) {
    set_error(error,
              "ROKAE read-only backend: RT start is not enabled "
              "(impedance plan is ready)");
  } else {
    set_error(error, "ROKAE read-only backend: realtime start is not enabled");
  }
  return false;
}

void RokaeBackend::stop() {}

bool RokaeBackend::push(const Command&, std::string* error) {
  set_error(error, "ROKAE read-only backend: command push is not enabled");
  return false;
}

BackendState RokaeBackend::state() const {
  return impl_ ? impl_->state : BackendState{};
}

bool RokaeBackend::hold(std::string* error) {
  set_error(error, "ROKAE read-only backend: hold is not enabled");
  return false;
}

bool RokaeBackend::emergency_stop() {
  return false;
}

bool RokaeBackend::healthy() const {
  return impl_ && impl_->connected;
}

bool RokaeBackend::configure_impedance(const ImpedanceConfig& config,
                                       std::string* error) {
  if (!impl_) {
    set_error(error, "ROKAE backend not initialised");
    return false;
  }
  ImpedanceValidation validation{};
  const StartPlan plan = build_impedance_start_plan(config, &validation);
  if (!validation.ok) {
    std::string message = "impedance rejected: ";
    message += impedance_error_name(validation.error);
    if (!validation.message.empty()) {
      message += ": " + validation.message;
    }
    set_error(error, message);
    return false;
  }
  impl_->impedance_config = config;
  impl_->impedance_plan = plan;
  impl_->impedance_configured = true;
  return true;
}

bool RokaeBackend::impedance_configured() const {
  return impl_ && impl_->impedance_configured;
}

StartPlan RokaeBackend::impedance_plan() const {
  return impl_ ? impl_->impedance_plan : StartPlan{};
}

std::string RokaeBackend::diagnostics() const {
  if (!impl_) {
    return "ROKAE backend not initialised";
  }
  const auto now_ns = steady_now_ns();
  return "type=" + impl_->type + " version=" + impl_->version + " id=" + impl_->id +
         " state_fresh=" + (impl_->receive_tracker.fresh(now_ns) ? "1" : "0") +
         " receive_misses=" +
         std::to_string(impl_->receive_tracker.consecutive_misses()) +
         " impedance_configured=" +
         (impl_->impedance_configured ? "1" : "0") +
         " impedance_calls=" + std::to_string(impl_->impedance_plan.calls.size());
}

}  // namespace jcheng_rt_executor

#endif  // JCHENG_HAVE_ROKAE
