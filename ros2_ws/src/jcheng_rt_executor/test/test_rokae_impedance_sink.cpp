// D16/D41 tests: the ROKAE RT seam forwards the impedance plan calls and
// propagates failures. No SDK, RT stream or hardware.

#include <array>
#include <cstddef>
#include <iostream>
#include <string>
#include <vector>

#include "jcheng_rt_executor/impedance_plan.hpp"
#include "jcheng_rt_executor/rokae_impedance_sink.hpp"

namespace {

using jcheng_rt_executor::build_impedance_start_plan;
using jcheng_rt_executor::execute_impedance_start_plan;
using jcheng_rt_executor::ImpedanceConfig;
using jcheng_rt_executor::ImpedanceMode;
using jcheng_rt_executor::RokaeImpedanceSink;
using jcheng_rt_executor::RokaeRtApi;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

class FakeRtApi final : public RokaeRtApi {
 public:
  std::vector<std::string> calls;
  std::string fail_at;

  bool set_joint_impedance(const std::array<double, 7>&, std::string* error) override {
    return record("setJointImpedance", error);
  }
  bool set_joint_impedance_damp(const std::array<double, 7>&, std::string* error) override {
    return record("setJointImpedanceDamp", error);
  }
  bool set_fc_jnt_pos_safety_threshold(double, std::string* error) override {
    return record("setFcJntPosSafetyThreshold", error);
  }
  bool set_filter_frequency(double, std::string* error) override {
    return record("setFilterFrequency", error);
  }
  bool start_move(ImpedanceMode mode, std::string* error) override {
    return record(mode == ImpedanceMode::kJointImpedance ? "startMove:impedance"
                                                         : "startMove:position",
                  error);
  }

 private:
  bool record(const std::string& name, std::string* error) {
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
  config.confirmed = true;
  config.max_position_deviation_rad = 0.0698;
  return config;
}

bool test_site_plan_forwarded_in_order() {
  FakeRtApi api;
  RokaeImpedanceSink sink(api);
  const auto plan = build_impedance_start_plan(site_config());
  CHECK(execute_impedance_start_plan(plan, sink));
  CHECK(api.calls.size() == 3);
  CHECK(api.calls[0] == "setJointImpedance");
  CHECK(api.calls[1] == "setFcJntPosSafetyThreshold");
  CHECK(api.calls[2] == "startMove:impedance");
  return true;
}

bool test_damping_and_filter_forwarded() {
  auto config = site_config();
  config.has_joint_damping = true;
  config.joint_damping = {1, 2, 3, 4, 5, 6, 7};
  config.joint_filter_cutoff_hz = 20.0;
  FakeRtApi api;
  RokaeImpedanceSink sink(api);
  CHECK(execute_impedance_start_plan(build_impedance_start_plan(config), sink));
  CHECK(api.calls.size() == 5);
  CHECK(api.calls[1] == "setJointImpedanceDamp");
  CHECK(api.calls[3] == "setFilterFrequency");
  return true;
}

bool test_position_mode_forwarded() {
  auto config = site_config();
  config.mode = ImpedanceMode::kJointPosition;
  FakeRtApi api;
  RokaeImpedanceSink sink(api);
  CHECK(execute_impedance_start_plan(build_impedance_start_plan(config), sink));
  CHECK(api.calls.size() == 1);
  CHECK(api.calls[0] == "startMove:position");
  return true;
}

bool test_failure_propagates_and_stops() {
  for (const char* step :
       {"setJointImpedance", "setFcJntPosSafetyThreshold", "startMove:impedance"}) {
    FakeRtApi api;
    api.fail_at = step;
    RokaeImpedanceSink sink(api);
    std::string error;
    CHECK(!execute_impedance_start_plan(build_impedance_start_plan(site_config()),
                                        sink, &error));
    CHECK(!api.calls.empty() && api.calls.back() == step);
    CHECK(error.find(step) != std::string::npos);
  }
  return true;
}

bool test_empty_plan_not_forwarded() {
  ImpedanceConfig config = site_config();
  config.confirmed = false;
  FakeRtApi api;
  RokaeImpedanceSink sink(api);
  std::string error;
  CHECK(!execute_impedance_start_plan(build_impedance_start_plan(config), sink,
                                      &error));
  CHECK(api.calls.empty());
  return true;
}

}  // namespace

int main() {
  if (!test_site_plan_forwarded_in_order()) return 1;
  if (!test_damping_and_filter_forwarded()) return 1;
  if (!test_position_mode_forwarded()) return 1;
  if (!test_failure_propagates_and_stops()) return 1;
  if (!test_empty_plan_not_forwarded()) return 1;
  std::cout << "rokae_impedance_sink: all checks passed\n";
  return 0;
}
