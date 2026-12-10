#include "ur_robot_driver/rtde_source_clock.hpp"

#include <cassert>
#include <cmath>
#include <limits>

using ur_robot_driver::RtdeSourceClock;
using ur_robot_driver::RtdeStreamClock;

int main()
{
  // First frame is anchored on the start request, including start latency.
  RtdeSourceClock clock(100.);
  assert(!clock.observe(4., 99.));
  assert(!clock.observe(std::numeric_limits<double>::quiet_NaN(), 100.));
  assert(clock.observe(4., 100.02).value() == 100.);
  assert(!clock.observe(4., 100.04));
  assert(!clock.observe(3.99, 100.04));
  RtdeSourceClock forward_step(100.);
  assert(forward_step.observe(4., 100.02).value() == 100.);
  const double recovered = forward_step.observe(7.05, 100.07).value();
  assert(std::abs(recovered - 100.02) < 1e-9);
  const double steady = clock.observe(4.05, 100.07).value();
  assert(std::abs(steady - 100.05) < .001);

  // Delay that lasts much longer than the freshness window never becomes
  // fresh solely because subsequent packets are evenly spaced.
  for (int i = 2; i <= 1000; ++i) {
    const double sample = 4. + i * .05;
    const double received = 100.32 + i * .05;
    const double source = clock.observe(sample, received).value();
    assert(received - source > .30);
  }
  const double catchup = clock.observe(54.4, 150.42).value();
  assert(150.42 - catchup < .021);

  // A new negotiated stream uses its own epoch, even for a reset device.
  RtdeSourceClock next(200.);
  assert(next.observe(.01, 200.03).value() == 200.);
  assert(next.observe(.06, 200.08).value() <= 200.08);

  // Replay the observed restart with the first RTDE frame skipped by the
  // publisher. Neither old-stream packets nor replayed ROS packets refresh it.
  RtdeStreamClock relayed;
  assert(relayed.observe({1000., 28530.2, 1000.008, 28530.24, 1000.048}, 1000.05));
  assert(!relayed.observe({1000., 28530.2, 1000.008, 5972.734, 1100.018}, 1100.02));
  const auto reset = relayed.observe({1100., 5972.734, 1100.018, 5972.784, 1100.068}, 1100.08);
  assert(reset && std::abs(*reset - 1100.05) < .001);
  assert(!relayed.observe({1000., 28530.2, 1000.008, 28530.25, 1000.058}, 1100.09));
  assert(!relayed.observe({1100., 5972.734, 1100.018, 5972.784, 1100.068}, 1100.1));
  assert(!relayed.observe({1200., 1., 1200.02, 1.05, 1200.07}, 1100.1));
  // A fresh ROS delivery of a delayed RTDE packet preserves its old source time.
  const auto delayed = relayed.observe({1100., 5972.734, 1100.018, 5972.834, 1100.42}, 1100.43);
  assert(delayed && 1100.43 - *delayed > .2);

  // Long-running healthy streams with bounded positive or negative drift.
  for (double rate : {.9994, 1.0006}) {
    RtdeSourceClock drifting(300.);
    for (int i = 0; i <= 144000; ++i) {
      const double received = 300.02 + i * .05;
      const double device = 2000. + i * .05 * rate;
      const double source = drifting.observe(device, received).value();
      assert(source <= received && received - source < .025);
    }
  }
}
