#pragma once
// D16/D41 — map the ordered impedance plan onto a ROKAE RT API seam.
//
// This header is SDK-free: the production SDK adapter implements RokaeRtApi
// (in the ROKAE build), and tests use a fake. RokaeImpedanceSink only forwards
// the plan calls; ordering and fail-closed behavior live in
// execute_impedance_start_plan().

#include <array>
#include <cstddef>
#include <string>

#include "jcheng_rt_executor/impedance_executor.hpp"

namespace jcheng_rt_executor {

class RokaeRtApi {
 public:
  virtual ~RokaeRtApi() = default;
  virtual bool set_joint_impedance(
      const std::array<double, kImpedanceDof>& stiffness, std::string* error) = 0;
  virtual bool set_joint_impedance_damp(
      const std::array<double, kImpedanceDof>& damping, std::string* error) = 0;
  virtual bool set_fc_jnt_pos_safety_threshold(double deviation_rad,
                                               std::string* error) = 0;
  virtual bool set_filter_frequency(double cutoff_hz, std::string* error) = 0;
  virtual bool start_move(ImpedanceMode mode, std::string* error) = 0;
};

class RokaeImpedanceSink final : public ImpedanceSink {
 public:
  explicit RokaeImpedanceSink(RokaeRtApi& api) : api_(api) {}

  bool set_joint_impedance(const std::array<double, kImpedanceDof>& stiffness,
                           std::string* error) override {
    return api_.set_joint_impedance(stiffness, error);
  }
  bool set_joint_impedance_damp(const std::array<double, kImpedanceDof>& damping,
                                std::string* error) override {
    return api_.set_joint_impedance_damp(damping, error);
  }
  bool set_fc_jnt_pos_safety_threshold(double deviation_rad,
                                       std::string* error) override {
    return api_.set_fc_jnt_pos_safety_threshold(deviation_rad, error);
  }
  bool set_filter_frequency(double cutoff_hz, std::string* error) override {
    return api_.set_filter_frequency(cutoff_hz, error);
  }
  bool start_move(ImpedanceMode mode, std::string* error) override {
    return api_.start_move(mode, error);
  }

 private:
  RokaeRtApi& api_;
};

}  // namespace jcheng_rt_executor
