// Runs without ROS:
//   g++ -std=c++17 -Wall -Wextra -I include -I /usr/include/eigen3 test/tip_speed_guard_test.cpp -o /tmp/guard_test && /tmp/guard_test
#include <cstdio>
#include <limits>
#include <random>

#include <laparo_twist_controller/tip_speed_guard.hpp>

using Guard = laparo_twist_controller::TipSpeedGuard;
using Vector7d = Guard::Vector7d;

static int failures = 0;
static void check(bool ok, const char* what) {
  std::printf("[%s] %s\n", ok ? "OK " : "BAD", what);
  failures += ok ? 0 : 1;
}

int main() {
  constexpr double dt = 1e-3;
  Guard::Config c;
  Guard g;
  g.configure(c);

  g.reset();
  bool tripped = false;
  for (int i = 0; i < 60000; ++i) tripped |= g.update(0.050, dt);
  check(!tripped, "60 s at the 50 mm/s command cap does not trip");

  // Measured joint velocity noise: the norm of three noisy components is biased
  // upwards, so it is the realistic way to trip by mistake.
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.006);
  g.reset();
  tripped = false;
  for (int i = 0; i < 60000; ++i) {
    tripped |= g.update(Eigen::Vector3d(0.050 + noise(rng), noise(rng), noise(rng)).norm(), dt);
  }
  check(!tripped, "60 s at 50 mm/s with 6 mm/s noise per axis does not trip");

  g.reset();
  tripped = g.update(0.5, dt);
  for (int i = 0; i < 50; ++i) tripped |= g.update(0.0, dt);
  check(!tripped, "a single 500 mm/s sample does not trip");

  g.reset();
  int ticks = 0;
  while (!g.update(0.100, dt) && ticks < 1000) ++ticks;
  check(g.tripped() && ticks < 20, "a step to 100 mm/s trips within 20 ms");

  bool again = false;
  for (int i = 0; i < 5000; ++i) again |= g.update(0.0, dt);
  check(g.tripped() && !again, "stays latched after the arm has stopped, and reports the trip once");
  g.reset();
  check(!g.tripped(), "reset (re-activation) releases it");

  check(g.update(std::numeric_limits<double>::quiet_NaN(), dt) && g.tripped(), "a NaN speed trips");

  for (const double fastest : {0.05, 0.3, 1.0, 2.5}) {
    Vector7d dq;
    dq << 0.1, -0.2, 1.0, 0.05, -0.97, 0.3, -0.4;
    dq *= fastest;
    g.reset();
    g.beginStop(dq);
    Vector7d last = dq, last_acc = Vector7d::Zero();
    double acc = 0.0, jerk = 0.0, skew = 0.0, rise = 0.0;
    for (int i = 0; i < 2000; ++i) {
      const Vector7d v = g.stopCommand(dt);
      const Vector7d a = (v - last) / dt;
      acc = std::max(acc, a.cwiseAbs().maxCoeff());
      jerk = std::max(jerk, ((a - last_acc) / dt).cwiseAbs().maxCoeff());
      rise = std::max(rise, v.norm() - last.norm());
      skew = std::max(skew, (v - dq * (v.dot(dq) / dq.squaredNorm())).norm());
      last = v;
      last_acc = a;
    }
    std::printf("      fastest joint %.2f rad/s: stop %.0f ms, |ddq| %.2f, |dddq| %.0f\n", fastest,
                g.stopDuration() * 1e3, acc, jerk);
    check(last.isZero(0.0) && acc <= c.max_acceleration && jerk <= c.max_jerk,
          "ends at exactly zero inside the acceleration and jerk ceilings");
    check(skew < 1e-12 && rise <= 1e-12, "keeps the joint proportions and never speeds up");
  }

  auto with = [&](double limit) { Guard::Config x; x.limit = limit; return Guard::valid(x, 0.05); };
  check(with(0.06) && with(0.10), "0.06 and 0.10 m/s are accepted");
  check(!with(0.0) && !with(-1.0) && !with(0.05) && !with(0.11) && !with(1e9) &&
            !with(std::numeric_limits<double>::infinity()) &&
            !with(std::numeric_limits<double>::quiet_NaN()),
        "0, negative, at the command cap, above 0.10, inf and NaN are refused");

  std::printf("%s\n", failures == 0 ? "all passed" : "FAILED");
  return failures == 0 ? 0 : 1;
}
