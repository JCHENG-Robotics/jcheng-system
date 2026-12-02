#pragma once
// ROKAE xCore read-only backend.
//
// This is the first R3f slice: it can connect, read NRT joint state and
// disconnect. It deliberately does not power the arm, start the 1 kHz loop or
// accept commands; `start`/`push`/`hold` return false until the realtime slice
// is implemented and qualified on the target.

#include <memory>
#include <string>

#include "jcheng_rt_executor/backend.hpp"
#include "jcheng_rt_executor/impedance_plan.hpp"

namespace jcheng_rt_executor {

#ifdef JCHENG_HAVE_ROKAE

class RokaeBackend final : public Backend {
 public:
  RokaeBackend(std::string remote_ip, std::string local_ip);
  ~RokaeBackend() override;

  bool connect(std::string* error) override;
  void disconnect() override;
  bool start(std::string* error) override;
  void stop() override;
  bool push(const Command& command, std::string* error) override;
  [[nodiscard]] BackendState state() const override;
  bool hold(std::string* error) override;
  bool emergency_stop() override;
  [[nodiscard]] bool healthy() const override;

  // D16/D41: validate and store the impedance start plan. This does not start
  // RT or motion; start() remains disabled in the read-only backend.
  bool configure_impedance(const ImpedanceConfig& config, std::string* error);
  [[nodiscard]] bool impedance_configured() const;
  [[nodiscard]] StartPlan impedance_plan() const;

  [[nodiscard]] std::string diagnostics() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

#endif  // JCHENG_HAVE_ROKAE

}  // namespace jcheng_rt_executor
