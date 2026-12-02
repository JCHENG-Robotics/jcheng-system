// D16/D41 tests: ROKAE joint-impedance validation and pre-startMove plan.
// ROS-free and SDK-free; no RT start, no hardware.

#include <cmath>
#include <iostream>

#include "jcheng_rt_executor/impedance_plan.hpp"

namespace {

using jcheng_rt_executor::build_impedance_start_plan;
using jcheng_rt_executor::ImpedanceConfig;
using jcheng_rt_executor::ImpedanceError;
using jcheng_rt_executor::ImpedanceMode;
using jcheng_rt_executor::ImpedanceValidation;
using jcheng_rt_executor::StartCallKind;
using jcheng_rt_executor::validate_impedance;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

ImpedanceConfig site_config() {
  ImpedanceConfig config{};
  config.mode = ImpedanceMode::kJointImpedance;
  config.joint_stiffness = {100.0, 100.0, 100.0, 80.0, 80.0, 80.0, 80.0};
  config.joint_damping = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  config.has_joint_damping = false;
  config.max_position_deviation_rad = 0.0698;
  config.joint_filter_cutoff_hz = 0.0;
  config.confirmed = true;
  return config;
}

bool test_site_plan() {
  const auto plan = build_impedance_start_plan(site_config());
  CHECK(plan.mode == ImpedanceMode::kJointImpedance);
  CHECK(plan.calls.size() == 3);
  CHECK(plan.calls[0].kind == StartCallKind::kSetJointImpedance);
  CHECK(plan.calls[0].values[0] == 100.0);
  CHECK(plan.calls[0].values[3] == 80.0);
  CHECK(plan.calls[1].kind == StartCallKind::kSetFcJntPosSafetyThreshold);
  CHECK(std::abs(plan.calls[1].scalar - 0.0698) < 1e-12);
  CHECK(plan.calls[2].kind == StartCallKind::kStartMove);
  CHECK(plan.calls[2].mode == ImpedanceMode::kJointImpedance);
  return true;
}

bool test_damping_and_filter_calls() {
  auto config = site_config();
  config.joint_damping = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0};
  config.has_joint_damping = true;
  config.joint_filter_cutoff_hz = 20.0;
  const auto plan = build_impedance_start_plan(config);
  CHECK(plan.calls.size() == 5);
  CHECK(plan.calls[1].kind == StartCallKind::kSetJointImpedanceDamp);
  CHECK(plan.calls[1].values[6] == 7.0);
  CHECK(plan.calls[3].kind == StartCallKind::kSetFilterFrequency);
  CHECK(plan.calls[3].scalar == 20.0);
  CHECK(plan.calls[4].kind == StartCallKind::kStartMove);
  return true;
}

bool test_unconfirmed_is_rejected() {
  auto config = site_config();
  config.confirmed = false;
  ImpedanceValidation validation{};
  const auto plan = build_impedance_start_plan(config, &validation);
  CHECK(!validation.ok);
  CHECK(validation.error == ImpedanceError::kUnconfirmed);
  CHECK(plan.calls.empty());
  return true;
}

bool test_stiffness_and_ceilings() {
  auto config = site_config();
  config.joint_stiffness[0] = 0.0;
  CHECK(validate_impedance(config).error == ImpedanceError::kStiffness);
  config = site_config();
  config.joint_stiffness[0] = 3001.0;
  CHECK(validate_impedance(config).error == ImpedanceError::kStiffnessCeiling);
  config = site_config();
  config.joint_stiffness[4] = 301.0;
  CHECK(validate_impedance(config).error == ImpedanceError::kStiffnessCeiling);
  config = site_config();
  config.joint_stiffness[4] = 300.0;
  CHECK(validate_impedance(config).ok);
  return true;
}

bool test_damping_negative_is_rejected() {
  auto config = site_config();
  config.has_joint_damping = true;
  config.joint_damping[6] = -1.0;
  CHECK(validate_impedance(config).error == ImpedanceError::kDamping);
  return true;
}

bool test_deviation_and_filter() {
  auto config = site_config();
  config.max_position_deviation_rad = 0.5;
  CHECK(validate_impedance(config).error == ImpedanceError::kDeviation);
  config = site_config();
  config.joint_filter_cutoff_hz = 0.5;
  CHECK(validate_impedance(config).error == ImpedanceError::kFilter);
  config = site_config();
  config.joint_filter_cutoff_hz = 1000.0;
  CHECK(validate_impedance(config).ok);
  return true;
}

bool test_position_mode_has_no_impedance_calls() {
  auto config = site_config();
  config.mode = ImpedanceMode::kJointPosition;
  config.confirmed = false;
  const auto plan = build_impedance_start_plan(config);
  CHECK(plan.mode == ImpedanceMode::kJointPosition);
  CHECK(plan.calls.size() == 1);
  CHECK(plan.calls[0].kind == StartCallKind::kStartMove);
  CHECK(plan.calls[0].mode == ImpedanceMode::kJointPosition);
  return true;
}

bool test_error_names() {
  CHECK(std::string(jcheng_rt_executor::impedance_error_name(
            ImpedanceError::kUnconfirmed)) == "IMPEDANCE_UNCONFIRMED");
  CHECK(std::string(jcheng_rt_executor::impedance_error_name(
            ImpedanceError::kStiffnessCeiling)) ==
        "IMPEDANCE_STIFFNESS_CEILING");
  return true;
}

}  // namespace

int main() {
  if (!test_site_plan()) return 1;
  if (!test_damping_and_filter_calls()) return 1;
  if (!test_unconfirmed_is_rejected()) return 1;
  if (!test_stiffness_and_ceilings()) return 1;
  if (!test_damping_negative_is_rejected()) return 1;
  if (!test_deviation_and_filter()) return 1;
  if (!test_position_mode_has_no_impedance_calls()) return 1;
  if (!test_error_names()) return 1;
  std::cout << "impedance_plan: all checks passed\n";
  return 0;
}
