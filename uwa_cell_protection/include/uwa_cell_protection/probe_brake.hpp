// Copyright 2026 UWA contributors. SPDX-License-Identifier: Apache-2.0
#pragma once

#include "uwa_cell_protection/directional_probe.hpp"

#include <vector>

namespace uwa_cell_protection
{
struct ProbeSplineBounds
{
  ProbeJoints velocity{};
  ProbeJoints acceleration{};
  ProbeJoints jerk{};
  bool valid = false;

  bool include(double duration, const std::vector<double> & q0, const std::vector<double> & v0,
    const std::vector<double> & a0, const std::vector<double> & q1, const std::vector<double> & v1,
    const std::vector<double> & a1)
  {
    if (!(duration > 0.0) || q0.size() != 6 || v0.size() != 6 || a0.size() != 6 ||
      q1.size() != 6 || v1.size() != 6 || a1.size() != 6) {return false;}
    for (size_t joint = 0; joint < velocity.size(); ++joint) {
      // Bernstein coefficients of JTC's quintic, relative to its start position.
      const double displacement = q1[joint] - q0[joint];
      const double left = v0[joint] * duration / 5.0;
      const double right = v1[joint] * duration / 5.0;
      const double curvature = duration * duration / 20.0;
      std::array<double, 6> coefficients{0.0, left, 2.0 * left + a0[joint] * curvature,
        displacement - 2.0 * right + a1[joint] * curvature, displacement - right, displacement};
      for (size_t degree = 5; degree >= 3; --degree) {
        double maximum = 0.0;
        for (size_t n = 0; n < degree; ++n) {
          coefficients[n] = (coefficients[n + 1] - coefficients[n]) * degree / duration;
          if (!std::isfinite(coefficients[n])) {return false;}
          maximum = std::max(maximum, std::abs(coefficients[n]));
        }
        auto & bound = degree == 5 ? velocity : degree == 4 ? acceleration : jerk;
        bound[joint] = std::max(bound[joint], maximum);
      }
    }
    return true;
  }
};

// A smooth retiming of the original path. Both derivatives of the time
// factor vanish at its endpoints. The integral gives the exact phase advance.
inline double probe_brake_factor(double s)
{
  const double remaining = 1.0 - s;
  return remaining * remaining * remaining * (1.0 + 3.0 * s + 6.0 * s * s);
}

inline double probe_brake_phase(double s)
{
  const double s2 = s * s;
  return s - s2 * s2 * (2.5 - 3.0 * s + s2);
}

inline double probe_brake_rate(double s)
{
  const double product = s * (1.0 - s);
  return 30.0 * product * product;
}

struct ProbeBrakeRamp
{
  double duration = 0.0;
  double start = 0.0;
  double phase = 0.0;

  double advance(double dt, double & factor)
  {
    if (!(dt > 0.0)) {return 0.0;}
    const double next = std::min(1.0, phase + dt / duration);
    const double increment = start * duration * (probe_brake_phase(next) - probe_brake_phase(phase));
    phase = next;
    factor = start * probe_brake_factor(phase);
    return std::max(0.0, increment) / dt;
  }
};

inline ProbeBrakeRamp make_probe_brake(
  double factor, double period, double limit, double maximum_duration, const std::vector<double> & velocity,
  const std::vector<double> & acceleration, const ProbeSplineBounds & spline)
{
  if (velocity.size() != 6 || acceleration.size() != 6 || !(period > 0.0) ||
    !std::isfinite(maximum_duration) || !(maximum_duration > 5.0 * period)) {
    return {missing_probe_value};
  }
  // Preserve enough controller samples to resolve the easing at both ends.
  double lower = 5.0 * period;
  auto finite = [](double value) {return std::isfinite(value);};
  for (size_t i = 0; i < velocity.size(); ++i) {
    if (!finite(velocity[i]) || !finite(acceleration[i])) {
      return {missing_probe_value};
    }
  }

  auto admissible = [&](double duration) {
      // Bound r²q'' + r'q' over eight intervals. The phase reached
      // is greatest at native scaling 1. The jerk bound applies across knots.
      for (unsigned part = 0; part < 8; ++part) {
        const double start = part / 8.0;
        const double end = (part + 1) / 8.0;
        const double r = factor * probe_brake_factor(start);
        const double r_rate = factor / duration * probe_brake_rate(std::clamp(0.5, start, end));
        const double distance = factor * duration * probe_brake_phase(end);
        for (size_t i = 0; i < velocity.size(); ++i) {
          const double a0 = std::abs(acceleration[i]);
          const double a = std::min(spline.acceleration[i], a0 + spline.jerk[i] * distance);
          const double v = std::min(spline.velocity[i],
            std::abs(velocity[i]) + distance * (a0 + 0.5 * spline.jerk[i] * distance));
          if (r * r * a + r_rate * v > limit) {return false;}
        }
      }
      return true;
    };
  // A longer ramp can encounter stronger path acceleration. Find the first
  // admissible duration without assuming that a longer one is always safer.
  double upper = lower;
  for (; upper < maximum_duration && !admissible(upper);
    upper = std::min(maximum_duration, upper * 1.25)) {lower = upper;}
  if (!admissible(upper)) {return {missing_probe_value};}
  for (unsigned step = 0; step < 12; ++step) {
    const double candidate = 0.5 * (lower + upper);
    if (admissible(candidate)) {upper = candidate;}
    else {lower = candidate;}
  }
  return {upper, factor};
}
}  // namespace uwa_cell_protection
