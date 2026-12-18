#pragma once
#include <cmath>
#include "se3_global_fusion/se3_filter.hpp"

namespace se3_global_fusion {
// Optional continuity across an odometry-frame reset. The filter keeps its
// continuous internal odom frame; map->raw_odom must include rebase().
class LioGuard {
public:
  double jump_m{0.0};  // zero preserves legacy frame handling
  enum Result { Accepted, Invalid, Old, Rebased };

  Result accept(double t, const manif::SE3d & raw, manif::SE3d & continuous) {
    if (!std::isfinite(t) || !Se3Filter::validPose(raw)) return Invalid;
    if (have_ && t <= last_t_) return Old;
    manif::SE3d next = rebased_ ? rebase_ * raw : raw;
    if (!Se3Filter::validPose(next)) return Invalid;
    manif::SE3d next_rebase = rebase_;
    Result result = Accepted;
    if (have_ && jump_m > 0.0) {
      const double dt = t - last_t_;
      const double travel = velocity_.head<3>().norm() * dt;
      if (!std::isfinite(travel)) return Invalid;
      if ((next.translation() - last_.translation()).norm() > jump_m + 2.0 * travel) {
        // A single scan extrapolation bridges the missing displacement. Long
        // gaps cannot be reconstructed from odometry alone; report the reset.
        next = last_ * manif::SE3Tangentd(velocity_ * std::min(dt, 1.0)).exp();
        next_rebase = next * raw.inverse();
        result = Rebased;
      }
    }
    if (!Se3Filter::validPose(next) || !Se3Filter::validPose(next_rebase)) return Invalid;
    Vector6d next_velocity = velocity_;
    if (have_) {
      const auto increment = last_.inverse() * next;
      if (!Se3Filter::validPose(increment)) return Invalid;
      next_velocity = increment.log().coeffs() / (t - last_t_);
      if (!next_velocity.allFinite()) return Invalid;
    }
    // Commit only after the finite checks, including division by a tiny dt.
    velocity_ = next_velocity;
    rebase_ = next_rebase;
    rebased_ = rebased_ || result == Rebased;
    last_ = continuous = next;
    last_t_ = t;
    have_ = true;
    return result;
  }
  const manif::SE3d & rebase() const { return rebase_; }
  bool rebased() const { return rebased_; }
private:
  bool have_{false}, rebased_{false};
  double last_t_{0.0};
  Vector6d velocity_{Vector6d::Zero()};
  manif::SE3d last_{manif::SE3d::Identity()}, rebase_{manif::SE3d::Identity()};
};
}  // namespace se3_global_fusion
