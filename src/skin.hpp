#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <gazebo/physics/Link.hh>
#include <ignition/math/Pose3.hh>

#include "actuator.hpp"

namespace hdu
{
// Each fold follows the two measured plate poses. These are visual updates
// only. Neither segment positions nor velocities are imposed on the solver.
class Skin
{
  using Link = gazebo::physics::LinkPtr;
  using Pose = ignition::math::Pose3d;
  using Vec = ignition::math::Vector3d;

  struct Piece
  {
    Link parent;
    uint32_t id{};
    Pose last;

    Piece(const Link & link, const std::string & name) : parent(link)
    {
      if (!parent->VisualId(name, id)) {
        throw std::runtime_error("Missing skin visual " + name);
      }
      parent->VisualPose(id, last);
    }

    void move(const Pose & pose)
    {
      if ((pose.Pos() - last.Pos()).Length() > 0.00004 ||
        (pose.Rot().Euler() - last.Rot().Euler()).Length() > 0.002)
      {
        parent->SetVisualPose(id, pose);
        last = pose;
      }
    }
  };

  std::vector<Piece> folds_, fingers_, spine_;
  std::array<Link, 4> plate_;

public:
  void load(const std::array<Link, 4> & plate)
  {
    plate_ = plate;
    for (int i = 0; i < 3; ++i) {
      for (const auto side : {"left", "right"}) {
        for (int j = 0; j < 13; ++j) {
          folds_.emplace_back(plate[i], std::string(side) + "_fold_" + std::to_string(j));
        }
      }
    }
    for (const int end : {0, 3}) {
      for (const auto side : {"left", "right"}) {
        for (int j = 0; j < 5; ++j) {
          fingers_.emplace_back(plate[end], std::string(side) + "_grip_" + std::to_string(j));
        }
      }
    }
    for (int j = 0; j < 7; ++j) {
      spine_.emplace_back(plate[1], "strain_" + std::to_string(j));
    }
  }

  void update(const Pressures & p)
  {
    std::size_t index = 0;
    for (int i = 0; i < 3; ++i) {
      const auto rel = plate_[i]->WorldPose().Inverse() * plate_[i + 1]->WorldPose();
      const double yaw = rel.Rot().Yaw();
      for (double y : {half_track, -half_track}) {
        const Vec a(0.004, y, 0.0);
        const Vec b = rel.Pos() + rel.Rot().RotateVector(Vec(-0.004, y, 0.0));
        for (int j = 0; j < 13; ++j) {
          const double t = (j + 1) / 14.;
          const Vec pos = a + (b - a) * t + Vec(0, -0.5 * yaw * t * (1 - t) * (b.X() - a.X()), 0);
          folds_[index++].move(Pose(pos, ignition::math::Quaterniond(0, 1.570796326795, yaw * t)));
        }
      }
      if (i == 1) {
        const Vec a(0, 0, 0.027);
        const Vec b = rel.Pos() + rel.Rot().RotateVector(a);
        for (int j = 0; j < 7; ++j) {
          const double t = (j + 0.5) / 7.;
          spine_[j].move(Pose(a + (b - a) * t, ignition::math::Quaterniond(0, 0, yaw * t)));
        }
      }
    }

    index = 0;
    for (int sign : {-1, 1}) {
      // Five short arc elements approximate a curling silicone finger.
      const double angle = std::min(1.706, curl(p[sign < 0 ? REAR : FRONT]));
      for (double y : {0.0467, -0.0467}) {
        double x = 0.0127, z = -0.005;
        for (int j = 0; j < 5; ++j) {
          const double a = (j + 0.5) * angle / 5.;
          const double dx = 0.008 * std::cos(a);
          const double dz = -0.008 * std::sin(a);
          fingers_[index++].move(Pose(sign * (x + dx / 2), y, z + dz / 2, 0, sign * a, 0));
          x += dx;
          z += dz;
        }
      }
    }
  }
};
}  // namespace hdu
