#pragma once
// D16/D41 — ROKAE joint-impedance start plan (ROS-free, SDK-free).
//
// This is the ordered call plan a ROKAE backend must issue *before*
// startMove(RtControllerMode::jointImpedance). It mirrors the field rules in
// RESS_0.8.6 (rokae_config.hpp / hardware_assembly.cpp) and the Python
// profile guard (jcheng_system_core/impedance.py).
//
// It does not call the SDK, start RT, or grant motion authority.

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace jcheng_rt_executor {

inline constexpr std::size_t kImpedanceDof = 7;
inline constexpr double kImpedancePi = 3.14159265358979323846;
inline constexpr double kMinDeviationRad = 2.0 * kImpedancePi / 180.0;
inline constexpr double kMaxDeviationRad = 15.0 * kImpedancePi / 180.0;
inline constexpr double kStiffnessCeilingLow = 3000.0;   // J1..J4 [Nm/rad]
inline constexpr double kStiffnessCeilingHigh = 300.0;   // J5..J7 [Nm/rad]
inline constexpr double kMinFilterHz = 1.0;
inline constexpr double kMaxFilterHz = 1000.0;

enum class ImpedanceMode { kJointPosition, kJointImpedance };

enum class ImpedanceError {
  kNone,
  kMode,
  kUnconfirmed,
  kStiffness,
  kStiffnessCeiling,
  kDamping,
  kDeviation,
  kFilter,
};

struct ImpedanceConfig {
  ImpedanceMode mode{ImpedanceMode::kJointPosition};
  std::array<double, kImpedanceDof> joint_stiffness{};
  std::array<double, kImpedanceDof> joint_damping{};
  // RESS: all-zero damping means "keep the controller default"; it is not a
  // setJointImpedanceDamp() call.
  bool has_joint_damping{false};
  double max_position_deviation_rad{0.0};
  double joint_filter_cutoff_hz{0.0};
  bool confirmed{false};
};

struct ImpedanceValidation {
  bool ok{true};
  ImpedanceError error{ImpedanceError::kNone};
  std::string message;
};

enum class StartCallKind {
  kSetJointImpedance,
  kSetJointImpedanceDamp,
  kSetFcJntPosSafetyThreshold,
  kSetFilterFrequency,
  kStartMove,
};

struct StartCall {
  StartCallKind kind{StartCallKind::kStartMove};
  std::array<double, kImpedanceDof> values{};
  double scalar{0.0};
  ImpedanceMode mode{ImpedanceMode::kJointPosition};
};

struct StartPlan {
  ImpedanceMode mode{ImpedanceMode::kJointPosition};
  std::vector<StartCall> calls;
};

inline const char* impedance_error_name(ImpedanceError error) {
  switch (error) {
    case ImpedanceError::kNone:
      return "NONE";
    case ImpedanceError::kMode:
      return "IMPEDANCE_MODE";
    case ImpedanceError::kUnconfirmed:
      return "IMPEDANCE_UNCONFIRMED";
    case ImpedanceError::kStiffness:
      return "IMPEDANCE_STIFFNESS";
    case ImpedanceError::kStiffnessCeiling:
      return "IMPEDANCE_STIFFNESS_CEILING";
    case ImpedanceError::kDamping:
      return "IMPEDANCE_DAMPING";
    case ImpedanceError::kDeviation:
      return "IMPEDANCE_DEVIATION";
    case ImpedanceError::kFilter:
      return "IMPEDANCE_FILTER";
  }
  return "IMPEDANCE_UNKNOWN";
}

inline ImpedanceValidation validate_impedance(const ImpedanceConfig& config) {
  ImpedanceValidation out{};
  if (config.mode == ImpedanceMode::kJointPosition) {
    return out;
  }
  if (!config.confirmed) {
    return {false, ImpedanceError::kUnconfirmed,
            "joint_impedance requires confirmed=true"};
  }
  for (std::size_t i = 0; i < kImpedanceDof; ++i) {
    const double value = config.joint_stiffness[i];
    if (!std::isfinite(value) || value <= 0.0) {
      return {false, ImpedanceError::kStiffness,
              "joint_stiffness[" + std::to_string(i + 1) + "] must be > 0"};
    }
    const double ceiling = i < 4 ? kStiffnessCeilingLow : kStiffnessCeilingHigh;
    if (value > ceiling) {
      return {false, ImpedanceError::kStiffnessCeiling,
              "joint_stiffness[" + std::to_string(i + 1) + "] exceeds " +
                  std::to_string(ceiling)};
    }
  }
  if (config.has_joint_damping) {
    for (std::size_t i = 0; i < kImpedanceDof; ++i) {
      const double value = config.joint_damping[i];
      if (!std::isfinite(value) || value <= 0.0) {
        return {false, ImpedanceError::kDamping,
                "joint_damping[" + std::to_string(i + 1) +
                    "] must be > 0 when provided"};
      }
    }
  }
  const double deviation = config.max_position_deviation_rad;
  if (!std::isfinite(deviation) || deviation < kMinDeviationRad ||
      deviation > kMaxDeviationRad) {
    return {false, ImpedanceError::kDeviation,
            "max_position_deviation_rad outside [2deg,15deg]"};
  }
  const double cutoff = config.joint_filter_cutoff_hz;
  if (cutoff != 0.0 &&
      (!std::isfinite(cutoff) || cutoff < kMinFilterHz || cutoff > kMaxFilterHz)) {
    return {false, ImpedanceError::kFilter,
            "joint_filter_cutoff_hz must be 0 or within [1,1000] Hz"};
  }
  return out;
}

inline StartPlan build_impedance_start_plan(const ImpedanceConfig& config,
                                            ImpedanceValidation* validation = nullptr) {
  const ImpedanceValidation checked = validate_impedance(config);
  if (validation != nullptr) {
    *validation = checked;
  }
  if (!checked.ok) {
    return StartPlan{config.mode, {}};
  }
  if (config.mode == ImpedanceMode::kJointPosition) {
    StartCall call{};
    call.kind = StartCallKind::kStartMove;
    call.mode = ImpedanceMode::kJointPosition;
    return StartPlan{ImpedanceMode::kJointPosition, {call}};
  }
  StartPlan plan{};
  plan.mode = ImpedanceMode::kJointImpedance;
  StartCall stiffness{};
  stiffness.kind = StartCallKind::kSetJointImpedance;
  stiffness.values = config.joint_stiffness;
  plan.calls.push_back(stiffness);
  if (config.has_joint_damping) {
    StartCall damping{};
    damping.kind = StartCallKind::kSetJointImpedanceDamp;
    damping.values = config.joint_damping;
    plan.calls.push_back(damping);
  }
  StartCall threshold{};
  threshold.kind = StartCallKind::kSetFcJntPosSafetyThreshold;
  threshold.scalar = config.max_position_deviation_rad;
  plan.calls.push_back(threshold);
  if (config.joint_filter_cutoff_hz > 0.0) {
    StartCall filter{};
    filter.kind = StartCallKind::kSetFilterFrequency;
    filter.scalar = config.joint_filter_cutoff_hz;
    plan.calls.push_back(filter);
  }
  StartCall start{};
  start.kind = StartCallKind::kStartMove;
  start.mode = ImpedanceMode::kJointImpedance;
  plan.calls.push_back(start);
  return plan;
}

}  // namespace jcheng_rt_executor
