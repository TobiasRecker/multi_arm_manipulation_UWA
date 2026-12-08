// Copyright 2026 UWA contributors. SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace uwa_cell_protection
{
using ProbeVector = std::array<double, 3>;
using ProbeJoints = std::array<double, 6>;
inline constexpr double missing_probe_value = std::numeric_limits<double>::quiet_NaN();

struct ProbeTare
{
  double first_sample = missing_probe_value;
  double sum = 0.0;
  double minimum = std::numeric_limits<double>::infinity();
  double maximum = -std::numeric_limits<double>::infinity();
  unsigned count = 0;

  bool observe(double timestamp, double force)
  {
    if (count == 0) {first_sample = timestamp;}
    sum += force;
    minimum = std::min(minimum, force);
    maximum = std::max(maximum, force);
    ++count;
    return timestamp - first_sample >= 1.0;
  }

  double offset() const {return sum / count;}

  double scatter() const {return std::max(offset() - minimum, maximum - offset());}
};

enum class ProbeSample {New, Repeated, Invalid};

inline ProbeSample probe_sample(double stamp, double & previous)
{
  if (!std::isfinite(stamp) || stamp < 0.0 || stamp < previous) {return ProbeSample::Invalid;}
  if (stamp == previous) {return ProbeSample::Repeated;}
  previous = stamp;
  return ProbeSample::New;
}

// The driver supplies force in the native TCP axes. Rotate to native base
// before comparing to the fixed direction of the approach.
inline double probe_force_projection(
  const ProbeVector & force, const std::array<double, 4> & xyzw, const ProbeVector & axis)
{
  const double x = xyzw[0], y = xyzw[1], z = xyzw[2], w = xyzw[3];
  const double norm_squared = x * x + y * y + z * z + w * w;
  if (!std::isfinite(norm_squared) || norm_squared < 0.25) {return missing_probe_value;}
  const ProbeVector cross{
    y * force[2] - z * force[1], z * force[0] - x * force[2], x * force[1] - y * force[0]};
  const ProbeVector base_force{
    force[0] + 2.0 * (w * cross[0] + y * cross[2] - z * cross[1]) / norm_squared,
    force[1] + 2.0 * (w * cross[1] + z * cross[0] - x * cross[2]) / norm_squared,
    force[2] + 2.0 * (w * cross[2] + x * cross[1] - y * cross[0]) / norm_squared};
  return base_force[0] * axis[0] + base_force[1] * axis[1] + base_force[2] * axis[2];
}
}  // namespace uwa_cell_protection
