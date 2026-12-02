#include "jcheng_rt_executor/rokae_rt_backend.hpp"

#ifdef JCHENG_HAVE_ROKAE

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rokae/robot.h>

#include "jcheng_rt_executor/impedance_executor.hpp"
#include "jcheng_rt_executor/rokae_impedance_sink.hpp"

namespace jcheng_rt_executor {
namespace {

constexpr std::size_t kDof = 7;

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

bool finite_joints(const Joints& values) {
  for (double value : values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

class SdkRtApi final : public RokaeRtApi {
 public:
  explicit SdkRtApi(std::shared_ptr<rokae::RtMotionControlCobot<kDof>> rt)
      : rt_(std::move(rt)) {}

  bool set_joint_impedance(const std::array<double, kDof>& stiffness,
                           std::string* error) override {
    std::error_code ec;
    rt_->setJointImpedance(stiffness, ec);
    if (ec) {
      set_error(error, ec.message());
      return false;
    }
    return true;
  }
  bool set_joint_impedance_damp(const std::array<double, kDof>& damping,
                                std::string* error) override {
    std::error_code ec;
    rt_->setJointImpedanceDamp(damping, ec);
    if (ec) {
      set_error(error, ec.message());
      return false;
    }
    return true;
  }
  bool set_fc_jnt_pos_safety_threshold(double deviation_rad,
                                       std::string* error) override {
    std::error_code ec;
    rt_->setFcJntPosSafetyThreshold(deviation_rad, ec);
    if (ec) {
      set_error(error, ec.message());
      return false;
    }
    return true;
  }
  bool set_filter_frequency(double cutoff_hz, std::string* error) override {
    std::error_code ec;
    rt_->setFilterFrequency(cutoff_hz, cutoff_hz, cutoff_hz, ec);
    if (ec) {
      set_error(error, ec.message());
      return false;
    }
    return true;
  }
  bool start_move(ImpedanceMode mode, std::string* error) override {
    try {
      rt_->startMove(mode == ImpedanceMode::kJointImpedance
                         ? rokae::RtControllerMode::jointImpedance
                         : rokae::RtControllerMode::jointPosition);
      return true;
    } catch (const std::exception& exc) {
      set_error(error, exc.what());
      return false;
    }
  }

 private:
  std::shared_ptr<rokae::RtMotionControlCobot<kDof>> rt_;
};

}  // namespace

struct RokaeRtBackend::Impl {
  std::string remote_ip;
  std::string local_ip;
  std::unique_ptr<rokae::ArRobot> robot;
  std::shared_ptr<rokae::RtMotionControlCobot<kDof>> rt;
  BackendState last_nrt{};
  bool connected{false};
  bool started{false};
  std::string type;
  std::string version;
  std::string id;

  ImpedanceConfig config{};
  StartPlan plan{};
  bool has_config{false};

  std::array<std::atomic<double>, kDof> target_q{};
  std::atomic<bool> has_target{false};
  std::atomic<bool> stop_requested{false};
  std::array<std::atomic<double>, kDof> measured_q{};
  std::array<std::atomic<double>, kDof> measured_v{};
  std::array<std::atomic<double>, kDof> measured_tau{};
  std::atomic<bool> measured_valid{false};
  std::atomic<std::int64_t> measured_stamp_ns{0};

  rokae::JointPosition loop() {
    rokae::JointPosition command(kDof);
    if (robot) {
      try {
        std::array<double, kDof> q{};
        std::array<double, kDof> v{};
        std::array<double, kDof> tau{};
        if (robot->getStateData(rokae::RtSupportedFields::jointPos_m, q) == 0 &&
            robot->getStateData(rokae::RtSupportedFields::jointVel_m, v) == 0 &&
            robot->getStateData(rokae::RtSupportedFields::tau_m, tau) == 0) {
          for (std::size_t i = 0; i < kDof; ++i) {
            measured_q[i].store(q[i], std::memory_order_relaxed);
            measured_v[i].store(v[i], std::memory_order_relaxed);
            measured_tau[i].store(tau[i], std::memory_order_relaxed);
          }
          measured_stamp_ns.store(steady_now_ns(), std::memory_order_relaxed);
          measured_valid.store(true, std::memory_order_relaxed);
        } else {
          measured_valid.store(false, std::memory_order_relaxed);
        }
      } catch (...) {
        measured_valid.store(false, std::memory_order_relaxed);
      }
    }
    if (stop_requested.load(std::memory_order_relaxed)) {
      command.setFinished();
      return command;
    }
    for (std::size_t i = 0; i < kDof; ++i) {
      command.joints[i] = has_target.load(std::memory_order_relaxed)
                              ? target_q[i].load(std::memory_order_relaxed)
                              : measured_q[i].load(std::memory_order_relaxed);
    }
    return command;
  }
};

RokaeRtBackend::RokaeRtBackend(std::string remote_ip, std::string local_ip)
    : impl_(std::make_unique<Impl>()) {
  impl_->remote_ip = std::move(remote_ip);
  impl_->local_ip = std::move(local_ip);
}

RokaeRtBackend::~RokaeRtBackend() {
  disconnect();
}

bool RokaeRtBackend::connect(std::string* error) {
  try {
    impl_->robot =
        std::make_unique<rokae::ArRobot>(impl_->remote_ip, impl_->local_ip);
    impl_->robot->connectToRobot(impl_->remote_ip, impl_->local_ip);
    std::error_code ec;
    const auto info = impl_->robot->robotInfo(ec);
    if (ec) {
      set_error(error, "ROKAE robotInfo: " + ec.message());
      impl_->robot.reset();
      return false;
    }
    if (info.joint_num != 7) {
      set_error(error, "ROKAE robot is not 7-axis");
      impl_->robot.reset();
      return false;
    }
    impl_->type = info.type;
    impl_->version = info.version;
    impl_->id = info.id;

    const auto q = impl_->robot->jointPos(ec);
    if (ec || q.size() != kDof) {
      set_error(error, "ROKAE NRT jointPos unavailable");
      impl_->robot.reset();
      return false;
    }
    const auto dq = impl_->robot->jointVel(ec);
    const auto tau = impl_->robot->jointTorque(ec);
    for (std::size_t i = 0; i < kDof; ++i) {
      impl_->last_nrt.q[i] = q[i];
      impl_->last_nrt.v[i] = dq.size() == kDof ? dq[i] : 0.0;
      impl_->last_nrt.tau[i] = tau.size() == kDof ? tau[i] : 0.0;
    }
    impl_->last_nrt.stamp_ns = steady_now_ns();
    impl_->last_nrt.quality = 1;
    impl_->last_nrt.valid_mask = 0x7F;
    impl_->last_nrt.connected = true;
    impl_->connected = true;
    return true;
  } catch (const std::exception& exc) {
    set_error(error, std::string("ROKAE connect: ") + exc.what());
    impl_->robot.reset();
    return false;
  }
}

void RokaeRtBackend::disconnect() {
  stop();
  if (impl_ && impl_->robot) {
    std::error_code ec;
    impl_->robot->disconnectFromRobot(ec);
    impl_->robot.reset();
  }
  if (impl_) {
    impl_->connected = false;
    impl_->last_nrt.connected = false;
  }
}

bool RokaeRtBackend::configure_impedance(const ImpedanceConfig& config,
                                         std::string* error) {
  if (!impl_) {
    set_error(error, "ROKAE RT backend not initialised");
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
  impl_->config = config;
  impl_->plan = plan;
  impl_->has_config = true;
  return true;
}

bool RokaeRtBackend::impedance_configured() const {
  return impl_ && impl_->has_config;
}

bool RokaeRtBackend::start(std::string* error) {
  if (!impl_ || !impl_->robot || !impl_->connected) {
    set_error(error, "ROKAE RT backend is not connected");
    return false;
  }
  if (impl_->started) {
    return true;
  }
  try {
    std::error_code ec;
    impl_->robot->setOperateMode(rokae::OperateMode::automatic, ec);
    if (ec) {
      set_error(error, "operate automatic: " + ec.message());
      return false;
    }
    impl_->robot->setPowerState(true, ec);
    if (ec) {
      set_error(error, "power on: " + ec.message());
      return false;
    }
    const auto q0 = impl_->robot->jointPos(ec);
    if (ec || q0.size() != kDof) {
      set_error(error, "read q0 failed");
      stop();
      return false;
    }
    for (std::size_t i = 0; i < kDof; ++i) {
      impl_->last_nrt.q[i] = q0[i];
    }
    impl_->last_nrt.stamp_ns = steady_now_ns();
    impl_->robot->setMotionControlMode(rokae::MotionControlMode::RtCommand, ec,
                                      false);
    if (ec) {
      set_error(error, "rt mode: " + ec.message());
      stop();
      return false;
    }
    impl_->rt = impl_->robot->getRtMotionController().lock();
    if (!impl_->rt) {
      set_error(error, "no RT controller");
      stop();
      return false;
    }
    impl_->robot->startReceiveRobotState(
        std::chrono::milliseconds(1),
        {rokae::RtSupportedFields::jointPos_m,
         rokae::RtSupportedFields::jointVel_m,
         rokae::RtSupportedFields::tau_m});

    impl_->stop_requested.store(false);
    for (std::size_t i = 0; i < kDof; ++i) {
      impl_->target_q[i].store(q0[i]);
    }
    impl_->has_target.store(true);
    impl_->measured_valid.store(false);
    std::function<rokae::JointPosition(void)> callback = [this]() {
      return impl_->loop();
    };
    impl_->rt->setControlLoop(callback, 0, true);

    ImpedanceConfig config{};
    if (impl_->has_config) {
      config = impl_->config;
    } else {
      config.mode = ImpedanceMode::kJointPosition;
    }
    ImpedanceValidation validation{};
    const StartPlan plan = build_impedance_start_plan(config, &validation);
    if (!validation.ok) {
      set_error(error, std::string("start plan rejected: ") +
                          impedance_error_name(validation.error));
      stop();
      return false;
    }
    SdkRtApi api(impl_->rt);
    RokaeImpedanceSink sink(api);
    std::string plan_error;
    if (!execute_impedance_start_plan(plan, sink, &plan_error)) {
      set_error(error, "start plan: " + plan_error);
      stop();
      return false;
    }
    impl_->rt->startLoop(false);
    impl_->started = true;
    return true;
  } catch (const std::exception& exc) {
    set_error(error, std::string("ROKAE RT start: ") + exc.what());
    stop();
    return false;
  }
}

void RokaeRtBackend::stop() {
  if (!impl_) {
    return;
  }
  impl_->stop_requested.store(true);
  if (impl_->rt) {
    try {
      impl_->rt->stopLoop();
    } catch (...) {
    }
    try {
      impl_->rt->stopMove();
    } catch (...) {
    }
  }
  impl_->started = false;
  if (impl_->robot) {
    std::error_code ec;
    impl_->robot->setPowerState(false, ec);
    impl_->robot->setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec,
                                      false);
  }
}

bool RokaeRtBackend::push(const Command& command, std::string* error) {
  if (!impl_ || !impl_->started) {
    set_error(error, "ROKAE RT backend is not started");
    return false;
  }
  if (!finite_joints(command.q) || !finite_joints(command.v) ||
      !finite_joints(command.a)) {
    set_error(error, "ROKAE RT command contains non-finite values");
    return false;
  }
  for (std::size_t i = 0; i < kDof; ++i) {
    impl_->target_q[i].store(command.q[i]);
  }
  impl_->has_target.store(true);
  return true;
}

BackendState RokaeRtBackend::state() const {
  if (!impl_) {
    return BackendState{};
  }
  if (!impl_->started) {
    return impl_->last_nrt;
  }
  const bool valid = impl_->measured_valid.load();
  if (!valid) {
    // No RT sample yet: return the last NRT snapshot (q0 at start) instead of a
    // zero state. The executor must not see fabricated zeros.
    BackendState fallback = impl_->last_nrt;
    fallback.connected = impl_->connected;
    return fallback;
  }
  BackendState state{};
  if (valid) {
    for (std::size_t i = 0; i < kDof; ++i) {
      state.q[i] = impl_->measured_q[i].load();
      state.v[i] = impl_->measured_v[i].load();
      state.tau[i] = impl_->measured_tau[i].load();
    }
    state.valid_mask = 0x7F;
    state.quality = 1;
  }
  state.stamp_ns = impl_->measured_stamp_ns.load();
  state.connected = impl_->connected;
  return state;
}

bool RokaeRtBackend::hold(std::string* error) {
  if (!impl_ || !impl_->started) {
    set_error(error, "ROKAE RT backend is not started");
    return false;
  }
  const bool valid = impl_->measured_valid.load();
  for (std::size_t i = 0; i < kDof; ++i) {
    impl_->target_q[i].store(valid ? impl_->measured_q[i].load()
                                   : impl_->target_q[i].load());
  }
  impl_->has_target.store(true);
  return true;
}

bool RokaeRtBackend::emergency_stop() {
  stop();
  return true;
}

bool RokaeRtBackend::healthy() const {
  return impl_ && impl_->connected;
}

std::string RokaeRtBackend::diagnostics() const {
  if (!impl_) {
    return "ROKAE RT backend not initialised";
  }
  return "type=" + impl_->type + " version=" + impl_->version +
         " id=" + impl_->id +
         " started=" + (impl_->started ? "1" : "0") +
         " measured_valid=" + (impl_->measured_valid.load() ? "1" : "0") +
         " impedance_configured=" + (impl_->has_config ? "1" : "0");
}

}  // namespace jcheng_rt_executor

#endif  // JCHENG_HAVE_ROKAE
