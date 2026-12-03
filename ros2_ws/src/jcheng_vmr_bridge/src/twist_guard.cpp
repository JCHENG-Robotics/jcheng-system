#include "jcheng_vmr_bridge/twist_guard.hpp"

#include <cmath>
#include <stdexcept>

namespace jcheng_vmr_bridge {

TwistGuard::TwistGuard(TwistLimits limits, std::chrono::milliseconds deadman)
    : limits_(limits), deadman_(deadman) {
    if (!(limits_.max_linear_mps > 0.0) || !std::isfinite(limits_.max_linear_mps)) {
        throw std::invalid_argument("max_linear_mps must be positive and finite");
    }
    if (!(limits_.max_angular_rps > 0.0) || !std::isfinite(limits_.max_angular_rps)) {
        throw std::invalid_argument("max_angular_rps must be positive and finite");
    }
    if (deadman_.count() <= 0) {
        throw std::invalid_argument("deadman must be positive");
    }
}

bool TwistGuard::accept(const Twist& raw, TimePoint now) {
    const bool finite = std::isfinite(raw.linear_x) &&
                        std::isfinite(raw.linear_y) &&
                        std::isfinite(raw.angular_z);
    const bool bounded = std::fabs(raw.linear_x) <= limits_.max_linear_mps &&
                         std::fabs(raw.linear_y) <= limits_.max_linear_mps &&
                         std::fabs(raw.angular_z) <= limits_.max_angular_rps;
    if (!finite || !bounded) {
        reset();
        return false;
    }
    last_ = raw;
    last_at_ = now;
    has_command_ = true;
    return true;
}

bool TwistGuard::sample(TimePoint now, Twist* out) const {
    if (!has_command_) {
        return false;
    }
    if (now - last_at_ > deadman_) {
        return false;
    }
    if (out != nullptr) {
        *out = last_;
    }
    return true;
}

void TwistGuard::reset() {
    has_command_ = false;
    last_ = Twist{};
}

}  // namespace jcheng_vmr_bridge
