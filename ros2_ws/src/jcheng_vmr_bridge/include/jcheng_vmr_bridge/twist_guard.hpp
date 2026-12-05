#pragma once

#include <chrono>

namespace jcheng_vmr_bridge {

struct Twist {
    double linear_x{0.0};
    double linear_y{0.0};
    double angular_z{0.0};
};

struct TwistLimits {
    double max_linear_mps{0.10};
    double max_angular_rps{0.30};
};

// Bounds and ages a velocity command without touching the vendor SDK.
//
// A rejected command clears the stored command, so the executor's next tick
// sees a stale guard and stops instead of replaying the last good value.
class TwistGuard {
   public:
    using TimePoint = std::chrono::steady_clock::time_point;

    TwistGuard(TwistLimits limits, std::chrono::milliseconds deadman);

    // Returns false for non-finite or over-limit values; a false return also
    // clears any previously accepted command.
    bool accept(const Twist& raw, TimePoint now);

    // True while a command was accepted within the deadman window.
    bool sample(TimePoint now, Twist* out) const;

    bool has_command() const { return has_command_; }
    void reset();

    const TwistLimits& limits() const { return limits_; }
    std::chrono::milliseconds deadman() const { return deadman_; }

   private:
    TwistLimits limits_;
    std::chrono::milliseconds deadman_;
    bool has_command_{false};
    Twist last_{};
    TimePoint last_at_{};
};

}  // namespace jcheng_vmr_bridge
