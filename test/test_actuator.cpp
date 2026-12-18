#include <cmath>
#include <iostream>
#include "actuator.hpp"

int main()
{
  using namespace hdu;
  int failures = 0;
  const auto check = [&failures](bool ok, const char * message) {
    if (!ok) {
      std::cerr << message << '\n';
      ++failures;
    }
  };
  check(stroke(-1.) == 0 && std::abs(stroke(30.) - 0.020288) < 1e-9, "pressure bounds");
  check(std::abs(stroke(12.5) - 0.0110134) < 1e-8, "interpolation");
  check(std::abs(curl(40.) - 1.7052) < 0.001, "gripper angle");
  check(friction(40., 0) > 10 * friction(0., 0), "gripper anchoring");
  check(friction(0., 0.01) < friction(0., -0.01), "passive scales");
  const std::array<Pressures, 6> forward{{
    {40, 0, 0, 0}, {40, 21, 21, 0}, {40, 21, 21, 40},
    {0, 21, 21, 40}, {0, 0, 0, 40}, {0, 0, 0, 0}}};
  const double times[] = {0.05, 0.25, 0.46, 0.55, 0.7, 0.96};
  for (int i = 0; i < 6; ++i) {
    auto expected = forward[i];
    check(gait(times[i], 1, 0, 21, 40).pressure == expected, "forward phase");
    std::swap(expected[REAR], expected[FRONT]);
    check(gait(times[i], -1, 0, 21, 40).pressure == expected, "reverse phase");
  }
  auto left = gait(0.2, 1, 0.38, 21, 40).pressure;
  auto right = gait(0.2, 1, -0.38, 21, 40).pressure;
  check(wrench(left, 0., 0., 0., 0.).second > 0., "left bending moment");
  check(wrench(right, 0., 0., 0., 0.).second < 0., "right bending moment");
  check(wrench(forward[1], stroke(21.), 0., 0., 0.).first == 0., "free extension equilibrium");
  Pressures actual{};
  fill(actual, forward[1], 0.19);
  check(std::abs(actual[LEFT] - 21. * (1 - std::exp(-1.))) < 1e-10, "fill lag");
  fill(actual, Pressures{}, 0.16);
  check(actual[LEFT] < 5. && actual[LEFT] > 4., "vent lag");
  return failures != 0;
}
