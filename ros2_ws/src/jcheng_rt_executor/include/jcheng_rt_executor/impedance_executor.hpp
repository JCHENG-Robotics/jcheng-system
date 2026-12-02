#pragma once
// D16/D41 — execute the ROKAE impedance start plan against a sink.
//
// The sink is the backend seam: a ROKAE implementation maps each call to the
// xCore SDK, while tests use a recording/failing fake. This layer owns only the
// ordering and fail-closed behavior; it never starts RT by itself and carries
// no motion authority.

#include <string>

#include "jcheng_rt_executor/impedance_plan.hpp"

namespace jcheng_rt_executor {

class ImpedanceSink {
 public:
  virtual ~ImpedanceSink() = default;
  virtual bool set_joint_impedance(
      const std::array<double, kImpedanceDof>& stiffness, std::string* error) = 0;
  virtual bool set_joint_impedance_damp(
      const std::array<double, kImpedanceDof>& damping, std::string* error) = 0;
  virtual bool set_fc_jnt_pos_safety_threshold(double deviation_rad,
                                               std::string* error) = 0;
  virtual bool set_filter_frequency(double cutoff_hz, std::string* error) = 0;
  virtual bool start_move(ImpedanceMode mode, std::string* error) = 0;
};

namespace detail {

inline void set_impedance_error(std::string* error, const std::string& message) {
  if (error != nullptr) {
    *error = message;
  }
}

inline const char* impedance_call_name(StartCallKind kind) {
  switch (kind) {
    case StartCallKind::kSetJointImpedance:
      return "setJointImpedance";
    case StartCallKind::kSetJointImpedanceDamp:
      return "setJointImpedanceDamp";
    case StartCallKind::kSetFcJntPosSafetyThreshold:
      return "setFcJntPosSafetyThreshold";
    case StartCallKind::kSetFilterFrequency:
      return "setFilterFrequency";
    case StartCallKind::kStartMove:
      return "startMove";
  }
  return "unknown";
}

}  // namespace detail

// Execute every planned call in order. The first failure stops the sequence and
// is reported with the step name; no later call is attempted.
inline bool execute_impedance_start_plan(const StartPlan& plan, ImpedanceSink& sink,
                                         std::string* error = nullptr) {
  if (plan.calls.empty()) {
    detail::set_impedance_error(error, "impedance start plan is empty");
    return false;
  }
  for (const auto& call : plan.calls) {
    bool ok = false;
    switch (call.kind) {
      case StartCallKind::kSetJointImpedance:
        ok = sink.set_joint_impedance(call.values, error);
        break;
      case StartCallKind::kSetJointImpedanceDamp:
        ok = sink.set_joint_impedance_damp(call.values, error);
        break;
      case StartCallKind::kSetFcJntPosSafetyThreshold:
        ok = sink.set_fc_jnt_pos_safety_threshold(call.scalar, error);
        break;
      case StartCallKind::kSetFilterFrequency:
        ok = sink.set_filter_frequency(call.scalar, error);
        break;
      case StartCallKind::kStartMove:
        ok = sink.start_move(call.mode, error);
        break;
    }
    if (!ok) {
      detail::set_impedance_error(
          error, std::string("impedance start failed at ") +
                     detail::impedance_call_name(call.kind) +
                     (error != nullptr && !error->empty() ? ": " + *error : ""));
      return false;
    }
  }
  return true;
}

}  // namespace jcheng_rt_executor
