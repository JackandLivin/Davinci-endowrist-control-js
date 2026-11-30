#pragma once

// Last line of defence on the MEASURED tip speed, and the stop it triggers.
// No ROS and no libfranka in here, so test/tip_speed_guard_test.cpp can run it.
//
// Why it exists: max_linear_velocity bounds the twist BEFORE the damped solve.
// Near a singularity the solve drops one combination of linear and angular
// velocity, and what is left is not the commanded twist. On 2026-11-29 18:36 a
// twist capped at 50 mm/s came out as more than 200 mm/s at the tip, with the
// posture term playing no part (it happens with the term switched off as well).

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

namespace laparo_twist_controller {

class TipSpeedGuard {
 public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;

  /// The limit may be tuned but not tuned away: on_configure refuses more [m/s].
  static constexpr double k_limit_ceiling{0.10};

  struct Config {
    double limit{0.06};             // [m/s]
    double filter_time{0.005};      // low-pass on the measured speed [s]
    double hold_time{0.010};        // filtered speed over the limit for this long trips [s]
    double max_acceleration{8.0};   // joint ceilings the stop has to respect [rad/s^2]
    double max_jerk{4000.0};        // [rad/s^3]
  };

  /// `max_commanded_speed`: below this the guard would trip on normal driving.
  static bool valid(const Config& c, double max_commanded_speed) {
    return std::isfinite(c.limit) && c.limit > max_commanded_speed && c.limit <= k_limit_ceiling &&
           std::isfinite(c.filter_time) && c.filter_time >= 0.0 && c.filter_time <= 0.02 &&
           std::isfinite(c.hold_time) && c.hold_time >= 0.0 && c.hold_time <= 0.05 &&
           c.max_acceleration > 0.0 && c.max_jerk > 0.0;
  }

  void configure(const Config& config) { config_ = config; }

  /// Only on_activate calls this: the latch is released by re-activating.
  void reset() {
    filtered_ = 0.0;
    over_time_ = 0.0;
    tripped_ = false;
    stop_from_.setZero();
    stop_elapsed_ = 0.0;
    stop_duration_ = 0.0;
  }

  /// Feed one measurement. True on the tick that trips, and only on that tick.
  bool update(double speed, double dt) {
    if (tripped_) {
      if (std::isfinite(speed)) {
        filtered_ += alpha(dt) * (speed - filtered_);  // keep reporting
      }
      return false;
    }
    if (!std::isfinite(speed)) {
      tripped_ = true;  // a speed we cannot measure is not a safe speed
      return true;
    }
    filtered_ += alpha(dt) * (speed - filtered_);
    over_time_ = filtered_ > config_.limit ? over_time_ + dt : 0.0;
    tripped_ = over_time_ > 0.0 && over_time_ >= config_.hold_time - 1e-9;
    return tripped_;
  }

  /// Start the stop from the last COMMANDED joint velocity.
  ///
  /// The whole vector is scaled by one factor. Stopping each joint at its own
  /// rate is not a stop: near a singularity fast joints cancel each other at the
  /// tip, and letting go of one first speeds the tip up (62 -> 149 mm/s in the
  /// replay of 18:36).
  void beginStop(const Vector7d& dq) {
    stop_from_ = dq;
    stop_elapsed_ = 0.0;
    const double fastest = dq.cwiseAbs().maxCoeff();
    // Peaks of the quintic 10x^3 - 15x^4 + 6x^5: 1.875 / T and 5.7735 / T^2.
    // 0.85 leaves the rate limiter downstream nothing to clip.
    stop_duration_ = std::max(1.875 * fastest / (0.85 * config_.max_acceleration),
                              std::sqrt(5.7735 * fastest / (0.85 * config_.max_jerk)));
  }

  /// The joint velocity for the next tick of the stop; exactly zero once done.
  Vector7d stopCommand(double dt) {
    stop_elapsed_ += dt;
    if (stop_elapsed_ >= stop_duration_) {
      return Vector7d::Zero();
    }
    const double x = stop_elapsed_ / stop_duration_;
    return (1.0 - x * x * x * (10.0 + x * (-15.0 + 6.0 * x))) * stop_from_;
  }

  [[nodiscard]] bool tripped() const { return tripped_; }
  [[nodiscard]] double speed() const { return filtered_; }
  [[nodiscard]] double stopDuration() const { return stop_duration_; }

 private:
  [[nodiscard]] double alpha(double dt) const {
    return config_.filter_time > 0.0 ? std::min(1.0, dt / config_.filter_time) : 1.0;
  }

  Config config_;
  double filtered_{0.0};
  double over_time_{0.0};
  bool tripped_{false};
  Vector7d stop_from_{Vector7d::Zero()};
  double stop_elapsed_{0.0};
  double stop_duration_{0.0};
};

}  // namespace laparo_twist_controller
