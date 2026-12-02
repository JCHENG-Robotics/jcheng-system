// D16/D41 tests: ordered, fail-closed execution of the impedance start plan.
// Fake sink only; no SDK, RT stream or hardware.

#include <iostream>
#include <string>
#include <vector>

#include "jcheng_rt_executor/impedance_executor.hpp"

namespace {

using jcheng_rt_executor::build_impedance_start_plan;
using jcheng_rt_executor::execute_impedance_start_plan;
using jcheng_rt_executor::ImpedanceConfig;
using jcheng_rt_executor::ImpedanceMode;
using jcheng_rt_executor::ImpedanceSink;
using jcheng_rt_executor::ImpedanceValidation;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

class FakeSink final : public ImpedanceSink {
 public:
  std::vector<std::string> calls;
  std::string fail_at;

  bool set_joint_impedance(const std::array<double, 7>& stiffness,
                           std::string* error) override {
    return record("setJointImpedance", error, stiffness[0]);
  }
  bool set_joint_impedance_damp(const std::array<double, 7>& damping,
                                std::string* error) override {
    return record("setJointImpedanceDamp", error, damping[0]);
  }
  bool set_fc_jnt_pos_safety_threshold(double deviation,
                                       std::string* error) override {
    return record("setFcJntPosSafetyThreshold", error, deviation);
  }
  bool set_filter_frequency(double cutoff, std::string* error) override {
    return record("setFilterFrequency", error, cutoff);
  }
  bool start_move(ImpedanceMode mode, std::string* error) override {
    return record(mode == ImpedanceMode::kJointImpedance ? "startMove:impedance"
                                                         : "startMove:position",
                  error, 0.0);
  }

 private:
  bool record(const std::string& name, std::string* error, double) {
    calls.push_back(name);
    if (name == fail_at) {
      if (error != nullptr) *error = name + " rejected";
      return false;
    }
    return true;
  }
};

ImpedanceConfig site_config() {
  ImpedanceConfig config{};
  config.mode = ImpedanceMode::kJointImpedance;
  config.joint_stiffness = {100.0, 100.0, 100.0, 80.0, 80.0, 80.0, 80.0};
  config.has_joint_damping = false;
  config.max_position_deviation_rad = 0.0698;
  config.confirmed = true;
  return config;
}

bool test_site_order() {
  FakeSink sink;
  const auto plan = build_impedance_start_plan(site_config());
  CHECK(execute_impedance_start_plan(plan, sink));
  CHECK(sink.calls.size() == 3);
  CHECK(sink.calls[0] == "setJointImpedance");
  CHECK(sink.calls[1] == "setFcJntPosSafetyThreshold");
  CHECK(sink.calls[2] == "startMove:impedance");
  return true;
}

bool test_damping_and_filter_order() {
  auto config = site_config();
  config.has_joint_damping = true;
  config.joint_damping = {1, 2, 3, 4, 5, 6, 7};
  config.joint_filter_cutoff_hz = 20.0;
  FakeSink sink;
  CHECK(execute_impedance_start_plan(build_impedance_start_plan(config), sink));
  CHECK(sink.calls.size() == 5);
  CHECK(sink.calls[0] == "setJointImpedance");
  CHECK(sink.calls[1] == "setJointImpedanceDamp");
  CHECK(sink.calls[2] == "setFcJntPosSafetyThreshold");
  CHECK(sink.calls[3] == "setFilterFrequency");
  CHECK(sink.calls[4] == "startMove:impedance");
  return true;
}

bool test_position_mode() {
  auto config = site_config();
  config.mode = ImpedanceMode::kJointPosition;
  FakeSink sink;
  CHECK(execute_impedance_start_plan(build_impedance_start_plan(config), sink));
  CHECK(sink.calls.size() == 1);
  CHECK(sink.calls[0] == "startMove:position");
  return true;
}

bool test_first_failure_stops_sequence() {
  const std::vector<std::string> steps = {
      "setJointImpedance", "setFcJntPosSafetyThreshold", "startMove:impedance"};
  for (const auto& step : steps) {
    FakeSink sink;
    sink.fail_at = step;
    std::string error;
    const bool ok = execute_impedance_start_plan(
        build_impedance_start_plan(site_config()), sink, &error);
    CHECK(!ok);
    CHECK(!sink.calls.empty());
    CHECK(sink.calls.back() == step);
    CHECK(error.find(step) != std::string::npos);
    // No call after the failing step.
    for (std::size_t i = 0; i + 1 < sink.calls.size(); ++i) {
      CHECK(sink.calls[i] != step);
    }
  }
  return true;
}

bool test_damping_failure_stops_before_threshold() {
  auto config = site_config();
  config.has_joint_damping = true;
  config.joint_damping = {1, 2, 3, 4, 5, 6, 7};
  FakeSink sink;
  sink.fail_at = "setJointImpedanceDamp";
  std::string error;
  CHECK(!execute_impedance_start_plan(build_impedance_start_plan(config), sink, &error));
  CHECK(sink.calls.size() == 2);
  CHECK(sink.calls[1] == "setJointImpedanceDamp");
  CHECK(error.find("setJointImpedanceDamp") != std::string::npos);
  return true;
}

bool test_empty_plan_is_rejected() {
  ImpedanceConfig config = site_config();
  config.confirmed = false;
  ImpedanceValidation validation{};
  const auto plan = build_impedance_start_plan(config, &validation);
  FakeSink sink;
  std::string error;
  CHECK(!validation.ok);
  CHECK(!execute_impedance_start_plan(plan, sink, &error));
  CHECK(sink.calls.empty());
  CHECK(error.find("empty") != std::string::npos);
  return true;
}

}  // namespace

int main() {
  if (!test_site_order()) return 1;
  if (!test_damping_and_filter_order()) return 1;
  if (!test_position_mode()) return 1;
  if (!test_first_failure_stops_sequence()) return 1;
  if (!test_damping_failure_stops_before_threshold()) return 1;
  if (!test_empty_plan_is_rejected()) return 1;
  std::cout << "impedance_executor: all checks passed\n";
  return 0;
}
