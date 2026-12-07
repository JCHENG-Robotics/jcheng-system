// D16/D41 hardware probe: execute the JCHENG impedance start plan on ROKAE RT,
// hold the current joint position for ~1 s, then stop. No trajectory, no
// gripper, no JCR_MMR_002. Build only with JCHENG_ENABLE_ROKAE (xCoreSDK 0.7.1).

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <rokae/robot.h>

#include "jcheng_rt_executor/impedance_executor.hpp"
#include "jcheng_rt_executor/impedance_plan.hpp"

namespace {

constexpr std::size_t kDof = 7;

class RokaeRtSink final : public jcheng_rt_executor::ImpedanceSink {
 public:
  explicit RokaeRtSink(
      std::shared_ptr<rokae::RtMotionControlCobot<kDof>> rt)
      : rt_(std::move(rt)) {}

  bool set_joint_impedance(const std::array<double, kDof>& stiffness,
                           std::string* error) override {
    std::error_code ec;
    rt_->setJointImpedance(stiffness, ec);
    if (ec) {
      if (error != nullptr) *error = ec.message();
      return false;
    }
    return true;
  }

  bool set_joint_impedance_damp(const std::array<double, kDof>& damping,
                                std::string* error) override {
    std::error_code ec;
    rt_->setJointImpedanceDamp(damping, ec);
    if (ec) {
      if (error != nullptr) *error = ec.message();
      return false;
    }
    return true;
  }

  bool set_fc_jnt_pos_safety_threshold(double deviation_rad,
                                       std::string* error) override {
    std::error_code ec;
    rt_->setFcJntPosSafetyThreshold(deviation_rad, ec);
    if (ec) {
      if (error != nullptr) *error = ec.message();
      return false;
    }
    return true;
  }

  bool set_filter_frequency(double cutoff_hz, std::string* error) override {
    std::error_code ec;
    rt_->setFilterFrequency(cutoff_hz, cutoff_hz, cutoff_hz, ec);
    if (ec) {
      if (error != nullptr) *error = ec.message();
      return false;
    }
    return true;
  }

  bool start_move(jcheng_rt_executor::ImpedanceMode mode,
                  std::string* error) override {
    try {
      rt_->startMove(mode == jcheng_rt_executor::ImpedanceMode::kJointImpedance
                         ? rokae::RtControllerMode::jointImpedance
                         : rokae::RtControllerMode::jointPosition);
      return true;
    } catch (const std::exception& exc) {
      if (error != nullptr) *error = exc.what();
      return false;
    }
  }

 private:
  std::shared_ptr<rokae::RtMotionControlCobot<kDof>> rt_;
};

jcheng_rt_executor::ImpedanceConfig site_config() {
  jcheng_rt_executor::ImpedanceConfig config{};
  config.mode = jcheng_rt_executor::ImpedanceMode::kJointImpedance;
  config.joint_stiffness = {100.0, 100.0, 100.0, 80.0, 80.0, 80.0, 80.0};
  config.joint_damping = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  config.has_joint_damping = false;  // all-zero = controller default
  config.max_position_deviation_rad = 0.0698;
  config.joint_filter_cutoff_hz = 0.0;
  config.confirmed = true;
  return config;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string robot_ip = argc > 1 ? argv[1] : "192.168.2.161";
  const std::string local_ip = argc > 2 ? argv[2] : "192.168.2.98";
  std::error_code ec;
  std::shared_ptr<rokae::RtMotionControlCobot<kDof>> rt;
  std::array<double, kDof> hold{};
  int cycles = 0;

  try {
    rokae::ArRobot robot(robot_ip, local_ip);
    robot.connectToRobot(robot_ip, local_ip);
    std::cout << "connected " << robot_ip << " local " << local_ip << "\n";

    robot.setOperateMode(rokae::OperateMode::automatic, ec);
    if (ec) {
      std::cerr << "operate automatic: " << ec.message() << "\n";
      return 2;
    }
    robot.setPowerState(true, ec);
    if (ec) {
      std::cerr << "power on: " << ec.message() << "\n";
      return 3;
    }
    const auto q0 = robot.jointPos(ec);
    if (ec || q0.size() != kDof) {
      std::cerr << "read q0 failed\n";
      return 4;
    }
    for (std::size_t i = 0; i < kDof; ++i) {
      hold[i] = q0[i];
      std::cout << "q0[" << i << "]=" << q0[i] << " ";
    }
    std::cout << "\n";

    robot.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec, false);
    if (ec) {
      std::cerr << "rt mode: " << ec.message() << "\n";
      return 5;
    }
    rt = robot.getRtMotionController().lock();
    if (!rt) {
      std::cerr << "no RT controller\n";
      return 6;
    }
    robot.startReceiveRobotState(std::chrono::milliseconds(1),
                                 {rokae::RtSupportedFields::jointPos_m});

    std::function<rokae::JointPosition(void)> callback = [&]() {
      rokae::JointPosition command(kDof);
      for (std::size_t i = 0; i < kDof; ++i) {
        command.joints[i] = hold[i];
      }
      ++cycles;
      if (cycles >= 1000) {
        command.setFinished();
      }
      return command;
    };
    rt->setControlLoop(callback);

    const auto config = site_config();
    jcheng_rt_executor::ImpedanceValidation validation{};
    const auto plan = jcheng_rt_executor::build_impedance_start_plan(
        config, &validation);
    if (!validation.ok) {
      std::cerr << "plan rejected: "
                << jcheng_rt_executor::impedance_error_name(validation.error)
                << " " << validation.message << "\n";
      return 7;
    }
    RokaeRtSink sink(rt);
    std::string error;
    if (!jcheng_rt_executor::execute_impedance_start_plan(plan, sink, &error)) {
      std::cerr << "execute plan failed: " << error << "\n";
      return 8;
    }
    std::cout << "execute_impedance_start_plan ok\n";

    rt->startLoop(true);
    std::cout << "loop finished cycles=" << cycles << "\n";
    rt->stopMove();
    std::cout << "stopMove ok\n";

    robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec, false);
    if (ec) {
      std::cerr << "back nrt: " << ec.message() << "\n";
    }
    const auto q1 = robot.jointPos(ec);
    if (!ec && q1.size() == kDof) {
      std::cout << "delta_deg:";
      for (std::size_t i = 0; i < kDof; ++i) {
        std::cout << " " << (q1[i] - hold[i]) * 180.0 / M_PI;
      }
      std::cout << "\n";
    }
    robot.setPowerState(false, ec);
    robot.disconnectFromRobot(ec);
    std::cout << "disconnected\n";
  } catch (const std::exception& exc) {
    std::cerr << "ABORT: " << exc.what() << "\n";
    try {
      if (rt) {
        rt->stopLoop();
        rt->stopMove();
      }
    } catch (...) {
    }
    return 10;
  }
  return 0;
}
