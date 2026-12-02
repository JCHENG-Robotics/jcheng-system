#pragma once
// ROKAE xCore RT backend (D16/D41, R7 slice).
//
// Separate from the read-only RokaeBackend. Built only when
// JCHENG_ENABLE_ROKAE_RT is enabled; start() powers the arm, selects RT mode,
// executes the impedance/position start plan and runs a 1 kHz callback that
// emits the latest pushed command. The callback also snapshots measured
// q/dq/tau for BackendState.
//
// Safety: default OFF; configure_impedance() is validated; stop() powers off;
// emergency_stop() is stop(). No trajectory/lease/authority logic here.

#include <memory>
#include <string>
#include <utility>

#include "jcheng_rt_executor/backend.hpp"
#include "jcheng_rt_executor/impedance_plan.hpp"

namespace jcheng_rt_executor {

#ifdef JCHENG_HAVE_ROKAE

class RokaeRtBackend final : public Backend {
 public:
  RokaeRtBackend(std::string remote_ip, std::string local_ip);
  ~RokaeRtBackend() override;

  bool connect(std::string* error) override;
  void disconnect() override;
  bool start(std::string* error) override;
  void stop() override;
  bool push(const Command& command, std::string* error) override;
  [[nodiscard]] BackendState state() const override;
  bool hold(std::string* error) override;
  bool emergency_stop() override;
  [[nodiscard]] bool healthy() const override;

  // D16/D41: validate and store the impedance plan used by start().
  bool configure_impedance(const ImpedanceConfig& config, std::string* error);
  [[nodiscard]] bool impedance_configured() const;

  [[nodiscard]] std::string diagnostics() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

#endif  // JCHENG_HAVE_ROKAE

}  // namespace jcheng_rt_executor
