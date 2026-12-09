// Copyright 2026 UWA contributors. SPDX-License-Identifier: Apache-2.0
#include <cassert>
#include <cmath>

#include "uwa_cell_protection/directional_probe.hpp"
#include "uwa_cell_protection/pause_ramp.hpp"
#include "uwa_cell_protection/probe_brake.hpp"

int main()
{
  using namespace uwa_cell_protection;
  double prior = missing_probe_value;
  assert(probe_sample(missing_probe_value, prior) == ProbeSample::Invalid);
  assert(probe_sample(10.0, prior) == ProbeSample::New);
  assert(probe_sample(10.0, prior) == ProbeSample::Repeated);
  assert(probe_sample(9.9, prior) == ProbeSample::Invalid);
  assert(probe_sample(10.002, prior) == ProbeSample::New);

  const auto orientation = std::array<double, 4>{0.0, 0.0, 1.0, 1.0};
  const auto axis = ProbeVector{0.0, 1.0, 0.0};
  const double bias = probe_force_projection({3.0, 0.0, 0.0}, orientation, axis);
  const double pressed = probe_force_projection({-2.0, 0.0, 0.0}, orientation, axis);
  assert(std::abs(bias - 3.0) < 1e-12);
  assert(std::abs(bias - pressed - 5.0) < 1e-12);
  assert(std::isnan(probe_force_projection({1.0, 2.0, 3.0}, {}, axis)));

  ProbeTare tare;
  assert(!tare.observe(20.0, 3.0));
  assert(!tare.observe(20.5, 2.5));
  assert(tare.observe(21.0, 3.5));
  assert(tare.offset() == 3.0 && tare.scatter() == 0.5);

  // At the approved joint velocity/acceleration, the contact ramp advances
  // virtual time by 250 ms before freezing. Later cycles cannot resume it.
  double factor = 1.0, phase = 0.0;
  for (int tick = 0; tick < 400; ++tick) {
    const double next = next_pause_factor(factor, true, 0.002, 0.2, 0.1, {0.1}, {0.0});
    phase += 0.001 * (factor + next);
    factor = next;
  }
  assert(factor == 0.0);
  assert(std::abs(phase - 0.25) < 1e-10);

  const std::vector<double> zero(6, 0.0);
  const std::vector<double> cruise(6, 0.008);
  ProbeSplineBounds spline;
  assert(spline.include(1.0, zero, cruise, zero, cruise, cruise, zero));
  assert(std::abs(spline.velocity[0] - 0.008) < 1e-12 && spline.acceleration[0] < 1e-12);
  assert(probe_brake_rate(0.0) == 0.0 && probe_brake_rate(1.0) == 0.0);
  auto brake = make_probe_brake(1.0, 0.002, 0.2, 0.5, cruise, zero, spline);
  assert(brake.duration >= 0.075 && brake.duration < 0.076);
  factor = 1.0;
  phase = 0.0;
  for (double dt : {0.002, 0.003, 0.005, 0.03, 0.03, 0.008, 0.002}) {
    const double initial = factor;
    const double progress = brake.advance(dt, factor);
    assert(progress >= 0.0 && progress <= initial && factor <= initial);
    phase += dt * progress;
  }
  assert(factor == 0.0 && std::abs(phase - 0.5 * brake.duration) < 1e-12);

  // A full quintic stroke has changing velocity and acceleration; inspect a
  // stop whose retiming crosses the nominal acceleration inflection point.
  ProbeSplineBounds rest_to_rest;
  constexpr double stroke = 0.055;
  const std::vector<double> endpoint(6, stroke);
  assert(rest_to_rest.include(3.0, zero, zero, zero, endpoint, zero, zero));
  const double phase_at_hit = 1.45;
  auto velocity_at = [](double t) {return stroke / 3.0 * probe_brake_rate(t / 3.0);};
  auto acceleration_at = [](double t) {
    const double s = t / 3.0;
    return stroke / 9.0 * 60.0 * s * (1.0 - s) * (1.0 - 2.0 * s);
  };
  brake = make_probe_brake(1.0, 0.002, 0.2, 0.5, std::vector<double>(6, velocity_at(phase_at_hit)),
    std::vector<double>(6, acceleration_at(phase_at_hit)), rest_to_rest);
  assert(brake.duration > 0.0 && brake.duration < 0.5);
  for (int i = 0; i <= 1000; ++i) {
    const double s = i / 1000.0;
    const double sample_phase = phase_at_hit + brake.duration * probe_brake_phase(s);
    const double r = probe_brake_factor(s);
    const double a = r * r * acceleration_at(sample_phase) -
      probe_brake_rate(s) / brake.duration * velocity_at(sample_phase);
    assert(std::abs(a) <= 0.2 + 1e-12);
  }
}
