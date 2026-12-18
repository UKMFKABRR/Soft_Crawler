#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace hdu
{
// Valve numbering follows the pneumatic circuit on slide 10.
using Pressures = std::array<double, 4>;
enum Channel { REAR, LEFT, RIGHT, FRONT };
constexpr double half_track = 0.027;  // m
constexpr double reference_speed = 0.0125;  // m/s
constexpr double reference_turn = 0.12;  // rad/s, joystick scaling only

template<std::size_t N>
double interpolate(double p, double step, const std::array<double, N> & table)
{
  const double u = std::clamp(p / step, 0.0, double(N - 1));
  const auto i = std::min<std::size_t>(static_cast<std::size_t>(u), N - 2);
  return table[i] + (u - i) * (table[i + 1] - table[i]);
}

// Slide 14 plots are treated as quasi-static, unloaded actuator responses.
// Values in the two tables are mm and degrees respectively.
inline double stroke(double kpa)
{
  constexpr std::array<double, 6> mm{0, 4.7087, 9.1218, 12.905, 16.607, 20.288};
  return 0.001 * interpolate(kpa, 5, mm);
}

inline double curl(double kpa)
{
  constexpr std::array<double, 7> deg{0, 25.6, 53.4, 78.3, 97.7, 110.8, 118.2};
  return interpolate(kpa, 10, deg) * 0.017453292519943295;
}

struct Demand
{
  Pressures pressure{};
  const char * phase = "idle";
};

// Dimensionless speed and steering. Positive turn inflates the right row
// more in forward travel. Reverse swaps both feet and the bend sense.
inline Demand gait(double cycle, double speed, double turn, double supply, double grip)
{
  if (std::abs(speed) < 1e-6) {
    return {};
  }
  const double u = cycle - std::floor(cycle);
  const double bias = std::clamp(turn, -1., 1.) * (speed < 0 ? -1 : 1);
  const double high = supply * std::min(1., std::abs(speed));
  const bool extend = u >= 0.10 && u < 0.61;
  Demand d;
  d.pressure[REAR] = u < 0.52 ? grip : 0;
  d.pressure[FRONT] = u >= 0.43 && u < 0.925 ? grip : 0;
  d.pressure[LEFT] = extend ? high * (1 - std::max(0., bias)) : 0;
  d.pressure[RIGHT] = extend ? high * (1 + std::min(0., bias)) : 0;
  if (speed < 0) {
    std::swap(d.pressure[REAR], d.pressure[FRONT]);
  }
  if (u < 0.10) d.phase = speed < 0 ? "anchor_front" : "anchor_rear";
  else if (u < 0.43) d.phase = "extend";
  else if (u < 0.52) d.phase = "anchor_both";
  else if (u < 0.61) d.phase = speed < 0 ? "release_front" : "release_rear";
  else if (u < 0.925) d.phase = "retract";
  else d.phase = speed < 0 ? "release_rear" : "release_front";
  return d;
}

inline void fill(Pressures & measured, const Pressures & target, double dt)
{
  for (std::size_t i = 0; i < measured.size(); ++i) {
    const bool foot = i == REAR || i == FRONT;
    const double tau = foot ? 0.065 : (target[i] > measured[i] ? 0.19 : 0.16);
    measured[i] += (target[i] - measured[i]) * (-std::expm1(-dt / tau));
  }
}

// virtual work: eL = x - b*theta, eR = x + b*theta.
// The two physical bellows in each section share an axial and a yaw DOF.
inline std::pair<double, double> wrench(const Pressures & p, double x,
  double theta, double dx, double omega)
{
  constexpr double k = 350.0;  // N/m per bellow, assumed
  constexpr double c = 6.0;    // N s/m per bellow, assumed
  const double fl = k * (stroke(p[LEFT]) - x + half_track * theta) -
    c * (dx - half_track * omega);
  const double fr = k * (stroke(p[RIGHT]) - x - half_track * theta) -
    c * (dx + half_track * omega);
  return {fl + fr, half_track * (fr - fl)};
}

inline double friction(double pressure, double axial_velocity)
{
  // The pad is the effective contact patch for the gripper and scales.
  // Smooth directional drag plus sharply increased traction after contact.
  const double passive = 0.095 - 0.04 * std::tanh(axial_velocity / 0.002);
  const double t = std::clamp((curl(pressure) - 1.05) / 0.55, 0.0, 1.0);
  return passive + 2.4 * t * t * (3 - 2 * t);
}
}  // namespace hdu
