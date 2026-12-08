// Copyright 2026 UWA contributors. SPDX-License-Identifier: Apache-2.0
#include <cassert>
#include <cmath>

#include "uwa_cell_protection/directional_probe.hpp"
#include "uwa_cell_protection/pause_ramp.hpp"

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
}
