#pragma once
// R3f backend seam: the executor core computes a command; the backend owns the
// device transport. FakeBackend is the CI/default implementation. A ROKAE
// backend (xCore) will implement the same interface; it is not compiled here
// until the SDK is available.

#include <cstdint>
#include <memory>
#include <string>

#include "jcheng_rt_executor/executor_core.hpp"

namespace jcheng_rt_executor {

struct BackendState {
  Joints q{};
  Joints v{};
  Joints tau{};
  std::int64_t stamp_ns{0};
  std::uint8_t quality{0};
  // Bit i is set when joint i's position/velocity came from the device
  // sample in this state, not from a default or last command.
  std::uint8_t valid_mask{0};
  bool connected{false};
};

class Backend {
 public:
  virtual ~Backend() = default;

  virtual bool connect(std::string* error) = 0;
  virtual void disconnect() = 0;
  virtual bool start(std::string* error) = 0;
  virtual void stop() = 0;
  virtual bool push(const Command& command, std::string* error) = 0;
  [[nodiscard]] virtual BackendState state() const = 0;
  virtual bool hold(std::string* error) = 0;
  virtual bool emergency_stop() = 0;
  [[nodiscard]] virtual bool healthy() const = 0;
};

// In-memory backend for tests and the fake node mode. It never claims a real
// measurement: quality stays 0 (unknown) and the state echoes the last command.
class FakeBackend final : public Backend {
 public:
  bool connect(std::string*) override {
    connected_ = true;
    return true;
  }
  void disconnect() override {
    connected_ = false;
    started_ = false;
  }
  bool start(std::string*) override {
    started_ = true;
    return true;
  }
  void stop() override { started_ = false; }
  bool push(const Command& command, std::string*) override {
    last_ = command;
    state_.q = command.q;
    state_.v = command.v;
    state_.tau = kZeroJoints;
    state_.stamp_ns = ++now_ns_;
    state_.quality = 0;
    state_.connected = connected_;
    return connected_ && started_;
  }
  [[nodiscard]] BackendState state() const override { return state_; }
  bool hold(std::string*) override {
    state_.v = kZeroJoints;
    return true;
  }
  bool emergency_stop() override {
    started_ = false;
    state_.v = kZeroJoints;
    return true;
  }
  [[nodiscard]] bool healthy() const override { return connected_ && started_; }
  [[nodiscard]] const Command& last_command() const { return last_; }

 private:
  bool connected_{false};
  bool started_{false};
  Command last_{};
  BackendState state_{};
  std::int64_t now_ns_{0};
};

inline std::unique_ptr<Backend> make_fake_backend() {
  return std::make_unique<FakeBackend>();
}

}  // namespace jcheng_rt_executor
