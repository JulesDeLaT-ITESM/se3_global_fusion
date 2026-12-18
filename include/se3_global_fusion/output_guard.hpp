#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/Core>
#include <manif/SE3.h>

namespace se3_global_fusion {
// Limits published alignment corrections, not motion supplied by LIO.
// Both limits default OFF; the filter estimate/covariance remain untouched.
class OutputGuard {
public:
  double speed{0.0}, acceleration{0.0};
  bool enabled() const { return speed > 0.0 && acceleration > 0.0; }
  void validate() const {
    if (!std::isfinite(speed) || !std::isfinite(acceleration) || speed < 0 || acceleration < 0)
      throw std::invalid_argument("output correction limits must be finite and nonnegative");
  }
  double lag() const { return lag_; }
  const manif::SE3d & output() const { return output_; }
  const Eigen::Vector3d & velocity() const { return velocity_; }
  double correctionAcceleration() const { return correction_acceleration_; }
  // Publication-only reset. The next correction starts at rest.
  void reset(double t, const manif::SE3d & target) {
    if (!std::isfinite(t) || !target.coeffs().allFinite()) return;
    have_ = true; active_ = false; last_t_ = t; lag_ = correction_acceleration_ = 0;
    output_ = previous_target_ = target; velocity_.setZero();
  }
  manif::SE3d apply(double t, const manif::SE3d & L, const manif::SE3d & target) {
    // Last finite output (identity before first valid input), even with limits
    // disabled: the final publication boundary must contain an upstream fault.
    if (!std::isfinite(t) || !L.coeffs().allFinite() || !target.coeffs().allFinite()) return output_;
    if (!enabled()) { reset(t, target); return target; }  // exact valid-input identity
    if (!have_) { reset(t, target); return target; }
    const double dt = t - last_t_;
    if (dt <= 0.0) return output_;
    // A missing-output interval is not a licence to spend seconds of correction
    // in one publication. Gaps are scored separately from nominal acceleration.
    const double h = dt > 0.15 ? 0.1 : dt;
    const OutputGuard before = *this;
    last_t_ = t;
    const auto desired = target * L;
    const Eigen::Vector3d predicted = (output_ * L).translation();
    const Eigen::Vector3d error = desired.translation() - predicted;
    const Eigen::Vector3d target_v =
      (desired.translation() - (previous_target_ * L).translation()) / dt;
    previous_target_ = target;
    const Eigen::Vector3d old_v = velocity_;
    active_ = active_ || error.norm() > speed * h ||
      (error / h - velocity_).norm() > acceleration * h;
    if (!active_) {
      velocity_ = error / dt;
      output_ = target;
      lag_ = 0.0;
    } else {
      // One-second lag feedback plus target feed-forward avoids permanent lag
      // while the alignment keeps correcting steady LIO drift.
      Eigen::Vector3d wanted = target_v + (error - target_v * h);
      if (wanted.norm() > speed) wanted *= speed / wanted.norm();
      Eigen::Vector3d dv = wanted - velocity_;
      if (dv.norm() > acceleration * h) dv *= acceleration * h / dv.norm();
      const Eigen::Vector3d step = (velocity_ + dv) * h;
      const Eigen::Vector3d position = predicted + step;
      output_ = manif::SE3d(position, desired.quat()) * L.inverse();
      // Use the observable c/dt on the next tick, including after a gap.
      velocity_ = step / dt;
      lag_ = (desired.translation() - position).norm();
      const Eigen::Vector3d exact_v = error / dt;
      if (lag_ < 1e-4 && error.norm() <= speed * h &&
          (exact_v - old_v).norm() <= acceleration * h) {
        output_ = target; velocity_ = exact_v; lag_ = 0.0; active_ = false;
      }
    }
    correction_acceleration_ = (velocity_ - old_v).norm() / dt;
    if (!output_.coeffs().allFinite() || !velocity_.allFinite() ||
        !std::isfinite(lag_) || !std::isfinite(correction_acceleration_)) {
      *this = before;
    }
    return output_;
  }
private:
  bool have_{false}, active_{false};
  double last_t_{0.0}, lag_{0.0}, correction_acceleration_{0.0};
  Eigen::Vector3d velocity_{Eigen::Vector3d::Zero()};
  manif::SE3d output_{manif::SE3d::Identity()}, previous_target_{manif::SE3d::Identity()};
};

// Source-time recovery policy, shared by ROS and deterministic tests. A GNSS
// outage arms at most one publication reset; an EKF reinitialization does not.
class OutputRecovery {
public:
  bool enabled{false};
  double offset_m{0.0}, confirm_s{5.0}, max_std_m{1.0};
  Eigen::Vector3d lag_xyz{Eigen::Vector3d::Zero()};
  unsigned long reanchor_count{0};
  double reanchor_stamp{-1.0}, reanchor_jump_m{0.0};
  void validate() const {
    if (!std::isfinite(offset_m) || offset_m < 0 || !std::isfinite(confirm_s) ||
        confirm_s <= 0 || !std::isfinite(max_std_m) || max_std_m <= 0 ||
        (offset_m > 0 && !enabled))
      throw std::invalid_argument("re-anchor needs finite positive dwell/std and both correction limits; offset=0 disables");
  }
  void invalidate(double t = -1) {
    qualification_start_ = healthy_start_ = -1; fixes_ = 0;
    if (std::isfinite(t)) last_observed_ = std::max(last_observed_, t);
  }
  // Call only for fresh, ordered fixes with valid status and positive finite
  // receiver covariance (even when too uncertain to qualify for a snap).
  void received(double t) {
    if (!enabled || offset_m <= 0 || !std::isfinite(t)) return;
    if (last_received_ >= 0 && t <= last_received_) { invalidate(); return; }
    tick(t);
    last_received_ = t;
  }
  // nis is from an unmodified-prior, hard-gated copy of the existing GNSS
  // update. nis<=9 also requires agreement within three combined sigmas.
  // local_sensor includes the lever arm; map_rotation is held fixed over the
  // qualification interval, so EKF corrections cannot mask GNSS/LIO mismatch.
  void observe(double now, double t, bool valid, bool accepted, double nis,
               const Eigen::Vector3d & sd, const Eigen::Vector3d & gnss,
               const Eigen::Vector3d & local_sensor, const Eigen::Matrix3d & map_rotation) {
    if (!enabled || offset_m <= 0) return;
    tick(now);
    if (!std::isfinite(now) || !std::isfinite(t) || t <= last_observed_ || now < t || now - t > 0.5 ||
        !valid || !accepted || !std::isfinite(nis) || nis < 0 || nis > 9 ||
        !sd.allFinite() || sd.minCoeff() <= 0 || sd.maxCoeff() > max_std_m ||
        !gnss.allFinite() || !local_sensor.allFinite() || !map_rotation.allFinite()) {
      if (std::isfinite(t)) last_observed_ = std::max(last_observed_, t);
      invalidate(); return;
    }
    last_observed_ = t;
    if (qualification_start_ >= 0 &&
        ((gnss - first_gnss_) - rotation_ * (local_sensor - first_local_)).norm() > 1.0) {
      invalidate(); return;
    }
    if (qualification_start_ < 0) {
      qualification_start_ = healthy_start_ = t;
      first_gnss_ = gnss; first_local_ = local_sensor; rotation_ = map_rotation;
    }
    last_healthy_ = t;
    ++fixes_;
  }
  void tick(double now) {
    if (!enabled || !std::isfinite(now)) return;
    if (now - last_healthy_ > 0.5) invalidate();
    if (ready_ && last_received_ >= 0 && now - last_received_ >= 30.0) episode_ = true;
  }
  double qualification(double now) const {
    return qualification_start_ >= 0 && now >= last_healthy_ && now-last_healthy_ <= .5 ?
      std::max(0.0, last_healthy_ - qualification_start_) : 0.0;
  }
  bool converging() const { return enabled && converging_; }
  const char * mode(double now) const {
    if (!enabled) return "disabled";
    if (reanchor_stamp >= 0 && now >= reanchor_stamp && now-reanchor_stamp <= 1.0) return "reanchored";
    return converging_ ? "converging" : "tracking";
  }
  // A stationary-target estimate only, not an assured ETA for a moving target.
  double expectedSettleTime(double speed, double acceleration) const {
    if (!enabled || lag_xyz.norm() <= .5) return 0;
    return lag_xyz.norm() / speed + speed / acceleration + 2.0;
  }
  bool update(double t, const Eigen::Vector3d & lag) {
    if (!enabled) { lag_xyz = lag; return false; }
    tick(t);
    lag_xyz = lag;
    if (lag.norm() > .5) { converging_ = true; settled_since_ = -1; }
    else {
      if (settled_since_ < 0) settled_since_ = t;
      if (t-settled_since_ >= 2.0) converging_ = false;
    }
    // After a snap, re-arm only after simultaneous low lag and healthy GNSS
    // for ten seconds. A subsequent new 30-second outage is still required.
    if (settled_since_ >= 0 && healthy_start_ >= 0 &&
        t-std::max(settled_since_, healthy_start_) >= 10 && t-last_healthy_ <= .5) {
      ready_ = true;
      episode_ = false;  // also expire an unused episode after full recovery
    }
    if (offset_m > 0 && ready_ && episode_ && lag.norm() > offset_m && fixes_ >= 10 &&
        qualification(t) >= confirm_s) {
      ++reanchor_count; reanchor_stamp = t; reanchor_jump_m = lag.norm();
      ready_ = episode_ = false;
      lag_xyz.setZero(); settled_since_ = t;
      return true;
    }
    return false;
  }
private:
  bool ready_{true}, episode_{false}, converging_{false};
  unsigned int fixes_{0};
  double last_received_{-1}, last_observed_{-1}, last_healthy_{-1};
  double qualification_start_{-1}, healthy_start_{-1}, settled_since_{-1};
  Eigen::Vector3d first_gnss_{Eigen::Vector3d::Zero()}, first_local_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d rotation_{Eigen::Matrix3d::Identity()};
};
}  // namespace se3_global_fusion
