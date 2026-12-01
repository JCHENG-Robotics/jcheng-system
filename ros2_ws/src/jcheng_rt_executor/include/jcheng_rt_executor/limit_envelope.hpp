#pragma once
// R3d limit envelope: a defence-in-depth check on the C++ side.
//
// The Python control plane remains the admission authority. This header is a
// second, cheap check so a malformed or mis-scaled plan cannot reach the 1 kHz
// loop even if the producer bypassed the Python validator. It is deliberately
// conservative: any sampled q/v/a outside the envelope rejects the segment.

#include <cmath>
#include <cstddef>
#include <vector>

#include "jcheng_rt_executor/executor_core.hpp"

namespace jcheng_rt_executor {

struct Limits {
  bool enabled{false};
  Joints q_min{};
  Joints q_max{};
  double v_max{0.0};
  double a_max{0.0};
};

struct ValidationResult {
  bool ok{true};
  const char* reason{""};
};

inline ValidationResult validate_segment(const Segment& seg, const Limits& limits,
                                         int samples = 21) {
  if (!limits.enabled) {
    return {};
  }
  if (seg.t1_ns <= seg.t0_ns) {
    return {false, "non-increasing segment time"};
  }

  for (std::size_t i = 0; i < seg.q0.size(); ++i) {
    if (seg.q0[i] < limits.q_min[i] || seg.q0[i] > limits.q_max[i]) {
      return {false, "q0 outside joint range"};
    }
    if (seg.q1[i] < limits.q_min[i] || seg.q1[i] > limits.q_max[i]) {
      return {false, "q1 outside joint range"};
    }
  }

  if (samples < 2) {
    samples = 2;
  }
  for (int k = 0; k < samples; ++k) {
    const double s = static_cast<double>(k) / static_cast<double>(samples - 1);
    const auto t = seg.t0_ns + static_cast<std::int64_t>(
                                   std::llround(s * static_cast<double>(seg.t1_ns - seg.t0_ns)));
    const Command cmd = detail::sample(seg, t);
    for (std::size_t i = 0; i < cmd.q.size(); ++i) {
      if (cmd.q[i] < limits.q_min[i] - 1e-9 || cmd.q[i] > limits.q_max[i] + 1e-9) {
        return {false, "sampled q outside joint range"};
      }
      if (std::abs(cmd.v[i]) > limits.v_max + 1e-9) {
        return {false, "sampled velocity above limit"};
      }
      if (std::abs(cmd.a[i]) > limits.a_max + 1e-9) {
        return {false, "sampled acceleration above limit"};
      }
    }
  }
  return {};
}

inline ValidationResult validate_plan(const std::vector<Segment>& segments,
                                      const Limits& limits) {
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const auto r = validate_segment(segments[i], limits);
    if (!r.ok) {
      return r;
    }
    if (i > 0) {
      const Segment& prev = segments[i - 1];
      if (prev.t1_ns != segments[i].t0_ns) {
        return {false, "plan is not time-contiguous"};
      }
      for (std::size_t j = 0; j < prev.q1.size(); ++j) {
        if (prev.q1[j] != segments[i].q0[j]) {
          return {false, "plan position discontinuity"};
        }
      }
    }
  }
  return {};
}

}  // namespace jcheng_rt_executor
