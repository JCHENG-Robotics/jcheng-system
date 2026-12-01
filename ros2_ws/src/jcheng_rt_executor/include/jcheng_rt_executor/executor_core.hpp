#pragma once
// R3b — real-time timed-segment executor core.
//
// This is the C++ half of the D12-C boundary. It owns only the physical
// execution state: the segment queue, the cursor, one-ahead preload, underrun
// hold and the HOLD/epoch fence. It does NOT own leases, safety, admission or
// terminal results; those stay in the Python control plane.
//
// The core is ROS-free and SDK-free on purpose: it is tested with a fake clock
// and a fake backend before any node, DDS or vendor SDK is involved.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace jcheng_rt_executor {

using Joints = std::array<double, 7>;

inline constexpr Joints kZeroJoints{};

struct Segment {
  std::int64_t t0_ns{0};
  std::int64_t t1_ns{0};
  Joints q0{};
  Joints q1{};
  Joints v0{};
  Joints v1{};

  [[nodiscard]] double duration_s() const {
    return static_cast<double>(t1_ns - t0_ns) / 1e9;
  }
};

struct Command {
  Joints q{};
  Joints v{};
};

namespace detail {

inline void hermite(const Segment& seg, double s, Command* out) {
  s = std::clamp(s, 0.0, 1.0);
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
  const double h10 = s3 - 2.0 * s2 + s;
  const double h01 = -2.0 * s3 + 3.0 * s2;
  const double h11 = s3 - s2;
  const double dh00 = 6.0 * s2 - 6.0 * s;
  const double dh10 = 3.0 * s2 - 4.0 * s + 1.0;
  const double dh01 = -6.0 * s2 + 6.0 * s;
  const double dh11 = 3.0 * s2 - 2.0 * s;
  const double t = seg.duration_s();
  if (t <= 0.0) {
    out->q = seg.q1;
    out->v = kZeroJoints;
    return;
  }
  for (std::size_t i = 0; i < out->q.size(); ++i) {
    out->q[i] = h00 * seg.q0[i] + h10 * t * seg.v0[i] + h01 * seg.q1[i] + h11 * t * seg.v1[i];
    out->v[i] = (dh00 * seg.q0[i] + dh10 * t * seg.v0[i] + dh01 * seg.q1[i] + dh11 * t * seg.v1[i]) / t;
  }
}

inline Command sample(const Segment& seg, std::int64_t now_ns) {
  Command out;
  if (seg.t1_ns <= seg.t0_ns) {
    out.q = seg.q1;
    out.v = kZeroJoints;
    return out;
  }
  const double s = static_cast<double>(now_ns - seg.t0_ns) /
                   static_cast<double>(seg.t1_ns - seg.t0_ns);
  hermite(seg, s, &out);
  return out;
}

}  // namespace detail

class ExecutorCore {
 public:
  explicit ExecutorCore(std::int64_t cycle_ns = 1'000'000, int max_debt_cycles = 4)
      : cycle_ns_(cycle_ns), max_debt_cycles_(max_debt_cycles) {}

  // A plan is accepted only with a strictly newer epoch. It replaces any
  // in-flight plan; the caller (Python) must have admitted it first.
  bool submit(std::uint64_t epoch, const std::vector<Segment>& segments, bool final = true) {
    if (epoch <= epoch_ || segments.empty()) {
      return false;
    }
    epoch_ = epoch;
    hold_ = false;
    current_.reset();
    pending_ = segments;
    index_ = 0;
    total_ = segments.size();
    final_ = final;
    completed_ = false;
    completion_q_.reset();
    return true;
  }

  // Refill: extend the future without touching the cursor.
  bool append(std::uint64_t epoch, const std::vector<Segment>& segments) {
    if (epoch != epoch_ || hold_ || segments.empty()) {
      return false;
    }
    pending_.insert(pending_.end(), segments.begin(), segments.end());
    total_ += segments.size();
    return true;
  }

  bool finalize(std::uint64_t epoch) {
    if (epoch != epoch_) {
      return false;
    }
    final_ = true;
    return true;
  }

  // HOLD is an epoch barrier: it drops the prepared successor and freezes the
  // last commanded position. A newer plan is required to move again.
  bool hold(std::uint64_t epoch) {
    if (epoch <= epoch_) {
      return false;
    }
    epoch_ = epoch;
    hold_epoch_ = epoch;
    hold_ = true;
    pending_.clear();
    current_.reset();
    last_command_.v = kZeroJoints;
    return true;
  }

  [[nodiscard]] Command tick(std::int64_t now_ns) {
    // No debt repayment: a late callback advances at most max_debt_cycles.
    if (last_tick_ns_.has_value() &&
        now_ns - *last_tick_ns_ > max_debt_cycles_ * cycle_ns_) {
      now_ns = *last_tick_ns_ + max_debt_cycles_ * cycle_ns_;
      debt_dropped_ = true;
    }
    last_tick_ns_ = now_ns;

    if (hold_) {
      return last_command_;
    }

    if (!current_.has_value()) {
      if (!pending_.empty() && now_ns >= pending_.front().t0_ns) {
        promote();
      } else {
        return last_command_;
      }
    }

    const Segment& cur = *current_;
    if (now_ns < cur.t0_ns) {
      Command out;
      out.q = cur.q0;
      return out;
    }
    if (now_ns < cur.t1_ns) {
      last_command_ = detail::sample(cur, now_ns);
      return last_command_;
    }

    // The current segment has ended.
    Command end;
    end.q = cur.q1;
    if (!pending_.empty()) {
      const Segment& next = pending_.front();
      if (now_ns >= next.t0_ns) {
        promote();
        last_command_ = detail::sample(*current_, now_ns);
        return last_command_;
      }
      // Gap: hold the endpoint until the successor's start.
      last_command_ = end;
      return last_command_;
    }

    current_.reset();
    last_command_ = end;
    if (final_ && index_ >= total_) {
      completed_ = true;
      completion_q_ = end.q;
    } else {
      ++underrun_count_;
    }
    return last_command_;
  }

  [[nodiscard]] bool holding() const { return hold_; }
  [[nodiscard]] std::uint64_t epoch() const { return epoch_; }
  [[nodiscard]] std::uint64_t hold_epoch() const { return hold_epoch_; }
  [[nodiscard]] const Segment* prepared() const {
    return pending_.empty() ? nullptr : &pending_.front();
  }
  [[nodiscard]] bool completed() const { return completed_; }
  [[nodiscard]] std::uint64_t underruns() const { return underrun_count_; }
  [[nodiscard]] bool debt_dropped() const { return debt_dropped_; }
  [[nodiscard]] std::size_t index() const { return index_; }
  [[nodiscard]] std::size_t total() const { return total_; }
  [[nodiscard]] const Command& last_command() const { return last_command_; }
  [[nodiscard]] const std::optional<Joints>& completion_q() const { return completion_q_; }

 private:
  void promote() {
    current_ = std::move(pending_.front());
    pending_.erase(pending_.begin());
    ++index_;
  }

  std::int64_t cycle_ns_;
  int max_debt_cycles_;

  std::uint64_t epoch_{0};
  std::uint64_t hold_epoch_{0};
  bool hold_{false};

  std::optional<Segment> current_;
  std::vector<Segment> pending_;
  std::size_t index_{0};
  std::size_t total_{0};
  bool final_{true};

  Command last_command_{};
  std::optional<std::int64_t> last_tick_ns_;
  std::uint64_t underrun_count_{0};
  bool debt_dropped_{false};
  bool completed_{false};
  std::optional<Joints> completion_q_;
};

}  // namespace jcheng_rt_executor
