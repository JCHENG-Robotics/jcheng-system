#include <gtest/gtest.h>

#include <chrono>
#include <limits>

#include "jcheng_vmr_bridge/twist_guard.hpp"

namespace {

using jcheng_vmr_bridge::Twist;
using jcheng_vmr_bridge::TwistGuard;
using jcheng_vmr_bridge::TwistLimits;
using TimePoint = TwistGuard::TimePoint;
using namespace std::chrono_literals;

TwistGuard makeGuard() {
    return TwistGuard(TwistLimits{0.10, 0.30}, 300ms);
}

TEST(TwistGuard, AcceptsBoundedCommandAndSamplesIt) {
    auto guard = makeGuard();
    const TimePoint t0{};
    ASSERT_TRUE(guard.accept(Twist{0.05, -0.02, 0.2}, t0));
    Twist out;
    ASSERT_TRUE(guard.sample(t0 + 100ms, &out));
    EXPECT_DOUBLE_EQ(out.linear_x, 0.05);
    EXPECT_DOUBLE_EQ(out.linear_y, -0.02);
    EXPECT_DOUBLE_EQ(out.angular_z, 0.2);
}

TEST(TwistGuard, RejectsOverLimitAndClearsTheCommand) {
    auto guard = makeGuard();
    const TimePoint t0{};
    ASSERT_TRUE(guard.accept(Twist{0.05, 0.0, 0.0}, t0));
    EXPECT_FALSE(guard.accept(Twist{0.11, 0.0, 0.0}, t0 + 10ms));
    EXPECT_FALSE(guard.has_command());
    Twist out;
    EXPECT_FALSE(guard.sample(t0 + 20ms, &out));
}

TEST(TwistGuard, RejectsNonFiniteValues) {
    auto guard = makeGuard();
    const TimePoint t0{};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(guard.accept(Twist{nan, 0.0, 0.0}, t0));
    EXPECT_FALSE(guard.accept(Twist{0.0, 0.0, std::numeric_limits<double>::infinity()}, t0));
    EXPECT_FALSE(guard.has_command());
}

TEST(TwistGuard, DeadmanExpiresAfterTheWindow) {
    auto guard = makeGuard();
    const TimePoint t0{};
    ASSERT_TRUE(guard.accept(Twist{0.02, 0.0, 0.0}, t0));
    Twist out;
    EXPECT_TRUE(guard.sample(t0 + 300ms, &out));
    EXPECT_FALSE(guard.sample(t0 + 301ms, &out));
}

TEST(TwistGuard, ResetDropsTheCommand) {
    auto guard = makeGuard();
    const TimePoint t0{};
    ASSERT_TRUE(guard.accept(Twist{0.02, 0.0, 0.0}, t0));
    guard.reset();
    EXPECT_FALSE(guard.has_command());
    Twist out;
    EXPECT_FALSE(guard.sample(t0, &out));
}

TEST(TwistGuard, RejectsInvalidLimits) {
    EXPECT_THROW(TwistGuard(TwistLimits{0.0, 0.3}, 300ms), std::invalid_argument);
    EXPECT_THROW(TwistGuard(TwistLimits{0.1, -1.0}, 300ms), std::invalid_argument);
    EXPECT_THROW(TwistGuard(TwistLimits{0.1, 0.3}, 0ms), std::invalid_argument);
}

}  // namespace
