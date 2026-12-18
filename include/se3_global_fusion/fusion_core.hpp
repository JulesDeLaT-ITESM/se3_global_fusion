// The fusion logic around Se3Filter, shared by fusion_node (ROS) and
// offline_filter (CSV replay), so the seconds-long offline loop runs exactly
// the code that runs on the car.
//
// Output and updates are decoupled. addLio() appends a pose to a 10 s history;
// the caller publishes X * L at once, with the current alignment. Every
// measurement is buffered and applied at its OWN time once LIO covers it.
// Queues are timestamp ordered; an already-consumed newer observation is
// rewound and replayed for up to 2 s / 512 observations. LIO is interpolated
// on SE(3) to each measurement time. Older out-of-window data is dropped.
//
// Why: the Ellipse-D's stamps carry its receiver latency while the LIO delivers
// within tens of ms, so on a live chain a fix arrives ~60 ms after the LIO pose
// of the same instant (Porsche rehearsal). Matching each LIO pose against fixes
// already received found none at all. Interpolating instead of taking the
// nearest sample also halved the error (0.36 -> 0.19 m median on the bag).
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#include "se3_global_fusion/se3_filter.hpp"

namespace se3_global_fusion
{

struct Fix       // raw GNSS: position only, per-axis 1-sigma
{
  double t;
  Eigen::Vector3d p;
  Eigen::Vector3d sd;
  bool recovery_valid{true};  // original receiver status/covariance, before floors
};
struct InsPose   // INS solution: position and attitude
{
  double t;
  manif::SE3d pose;
  Matrix6d R;
};
struct Course    // heading in map axes: INS heading, or GNSS course over ground
{
  double t;
  double yaw;
  double sd;
  double speed;  // course only; INS heading is valid at any speed
};

struct FusionConfig
{
  bool use_ins_pose{false}, use_gnss{true}, use_course{true}, use_ins_heading{false};
  double heading_min_speed{5.0};
  double heading_sd_min{5.0 * M_PI / 180.0};
  double ins_heading_sd_min{0.5 * M_PI / 180.0};
  double heading_max_dt{0.15};    // heading must be this close to a fix to seed
  double heading_offset{0.0};     // added to course (course vs the SBG body)
  double course_velocity_sd{0.0};  // additional transverse velocity uncertainty, m/s
  double course_accel_sd{0.0};     // course/body slip uncertainty, rad per (m/s^2)
  double gnss_z_r_scale{1.0};      // multiply raw GNSS height std, not INS covariance
  bool defer_position_seed{false};  // retain timestamp-matched fixes/headings until both arrive
  int reinit_after{5};            // consecutive gated position updates; 0 = off
  double history_s{10.0};
};

class FusionCore
{
public:
  // Arrival notifications: old observations replay silently during rewind.
  // Counters describe the recomputed posterior; prior callback results cannot
  // be retracted. Callbacks must not mutate filter/configuration.
  // Called after every new position/pose update, with its time and result.
  std::function<void(double, const UpdateResult &)> on_update;
  std::function<void(double)> on_seed, on_reanchor;
  // Optional read-only GNSS gate observation, including while INS is primary.
  std::function<void(const Fix &, const manif::SE3d &, const UpdateResult &)> on_gnss_gate;

  FusionConfig cfg;
  Se3Filter filter;

  long accepted{0}, rejected{0}, reanchors{0};
  long rewinds{0}, late_dropped{0}, duplicate_dropped{0}, invalid_dropped{0};
  double last_fix_t{0.0}, last_heading_t{0.0};

  UpdateResult gnssGate(const Fix & fix, const manif::SE3d & L) const
  {
    if (!valid(fix) || !Se3Filter::validPose(L)) {return {};}
    auto probe = filter;
    probe.setRobustK(0);
    return probe.updatePosition(fix.p, L, fixCovariance(fix));
  }

  // False for an out-of-order pose (ignored).
  bool addLio(double t, const manif::SE3d & L)
  {
    if (!std::isfinite(t) || !Se3Filter::validPose(L)) {++invalid_dropped; return false;}
    if (!hist_.empty() && t <= hist_.back().t) {return false;}
    // Cumulative path survives history pruning and GNSS outages. Only accepted
    // LIO samples contribute; map alignment corrections never enter it.
    const double distance = hist_.empty() ? 0.0 : hist_.back().distance +
      (L.translation() - hist_.back().pose.translation()).norm();
    if (!std::isfinite(distance)) {++invalid_dropped; return false;}
    hist_.push_back({t, L, distance});
    while (hist_.back().t - hist_.front().t > cfg.history_s) {hist_.pop_front();}
    process();
    filter.advanceOutput(t, L);
    return true;
  }
  void addFix(const Fix & f)
  {
    if (!valid(f)) {++invalid_dropped; return;}
    push(fix_, f); process();
  }
  void addIns(const InsPose & p)
  {
    if (!std::isfinite(p.t) || !Se3Filter::validPose(p.pose) ||
        !Se3Filter::validCovariance(p.R)) {++invalid_dropped; return;}
    push(ins_, p); process();
  }
  void addInsHeading(const Course & c)
  {
    if (!valid(c)) {++invalid_dropped; return;}
    if (cfg.defer_position_seed && !filter.initialized()) {
      push(seed_ins_hdg_, c);
      retrySeedFixes();
    }
    push(ins_hdg_, c);
    process();
  }
  void addCourse(const Course & c)
  {
    if (!valid(c)) {++invalid_dropped; return;}
    if (cfg.defer_position_seed && !filter.initialized()) {
      push(seed_course_, c);
      retrySeedFixes();
    }
    push(course_, c);
    process();
  }

  // Seed covariance: the fix's position variance and a loose attitude.
  static Matrix6d seedR(const Eigen::Matrix3d & pos)
  {
    Matrix6d R = Matrix6d::Zero();
    R.topLeftCorner<3, 3>() = pos;
    const double d = M_PI / 180.0;
    R.bottomRightCorner<3, 3>().diagonal() << d * d, d * d, 4.0 * d * d;
    return R;
  }

  // Stamps of the last ACCEPTED INS pose / INS heading update, for health.
  double lastInsUsed() const {return last_ins_used_t_;}
  double lastInsHeadingUsed() const {return last_ins_heading_used_t_;}

private:
  bool valid(const Fix & f) const
  {
    return std::isfinite(f.t) && f.p.allFinite() && f.sd.allFinite() &&
      (f.sd.array() >= 0.0).all() && Se3Filter::validCovariance(fixCovariance(f));
  }
  static bool valid(const Course & c)
  {
    return std::isfinite(c.t) && std::isfinite(c.yaw) && std::isfinite(c.sd) &&
      c.sd >= 0.0 && std::isfinite(c.sd * c.sd) && std::isfinite(c.speed);
  }
  template<class T>
  void push(std::deque<T> & b, const T & v)
  {
    if (!std::isfinite(v.t)) {++invalid_dropped; return;}
    auto at = std::lower_bound(b.begin(), b.end(), v.t,
      [](const T & a, double t) {return a.t < t;});
    if (at != b.end() && at->t == v.t) {++duplicate_dropped; return;}
    b.insert(at, v);
    if (b.size() > 4000) {b.pop_front();}  // a stalled LIO cannot grow this
  }

  // LIO pose at t, interpolated between the two poses around it. False when t
  // is outside the history.
  bool lioAt(double t, manif::SE3d & L, double & distance) const
  {
    if (hist_.empty() || t < hist_.front().t || t > hist_.back().t) {return false;}
    size_t i = 1;
    while (i < hist_.size() && hist_[i].t < t) {++i;}
    if (i == hist_.size()) {
      L = hist_.back().pose;
      distance = hist_.back().distance;
      return true;
    }
    const auto & a = hist_[i - 1];
    const auto & b = hist_[i];
    const double t0 = a.t, t1 = b.t;
    const auto & L0 = a.pose;
    const auto & L1 = b.pose;
    const double s = t1 > t0 ? (t - t0) / (t1 - t0) : 0.0;
    L = L0 * manif::SE3Tangentd(Vector6d((L0.inverse() * L1).log().coeffs() * s)).exp();
    distance = a.distance + s * (b.distance - a.distance);
    return true;
  }

  // Nearest buffered heading to t within heading_max_dt, not consumed.
  static const Course * nearest(const std::deque<Course> & b, double t, double max_dt)
  {
    const Course * best = nullptr;
    for (const auto & c : b) {
      if (std::abs(c.t - t) <= max_dt && (!best || std::abs(c.t - t) < std::abs(best->t - t))) {
        best = &c;
      }
    }
    return best;
  }

  const Course * seedHeading(
    const std::deque<Course> & queued, const std::deque<Course> & recent, double t) const
  {
    const Course * best = nearest(queued, t, cfg.heading_max_dt);
    if (cfg.defer_position_seed) {
      const Course * past = nearest(recent, t, cfg.heading_max_dt);
      if (past && (!best || std::abs(past->t - t) < std::abs(best->t - t))) {best = past;}
    }
    return best;
  }

  // A heading callback may arrive after its fix even when LIO already covers
  // both stamps. Retry retained fixes through the normal timestamp ordering;
  // never let a waiting raw fix block a full INS pose. push() bounds all caches.
  void retrySeedFixes()
  {
    while (!seed_fix_.empty()) {
      push(fix_, seed_fix_.back());
      seed_fix_.pop_back();
    }
  }

  // A heading near t to seed with: INS heading at any speed, else course while
  // moving fast enough for course to mean heading.
  bool headingNear(double t, double & yaw)
  {
    if (cfg.use_ins_heading) {
      if (const Course * c = seedHeading(ins_hdg_, seed_ins_hdg_, t)) {
        yaw = c->yaw;
        return true;
      }
    }
    if (cfg.use_course) {
      const Course * c = seedHeading(course_, seed_course_, t);
      if (c && c->speed > cfg.heading_min_speed) {yaw = c->yaw + cfg.heading_offset; return true;}
    }
    return false;
  }

  Eigen::Matrix3d fixCovariance(const Fix & f) const
  {
    Eigen::Vector3d sd = f.sd;
    sd.z() *= cfg.gnss_z_r_scale;
    return sd.array().square().matrix().asDiagonal();
  }

  // Course differs from body heading through transverse velocity noise and
  // sideslip. The latter grows with lateral acceleration v*yaw_rate. Estimate
  // yaw rate over 0.5 s of LIO to avoid differentiating noisy GNSS course.
  // Neither term applies to an INS heading, and both default to zero.
  double courseVariance(const Course & c, const manif::SE3d & L) const
  {
    double variance = std::pow(std::max(cfg.heading_sd_min, c.sd), 2);
    if (cfg.course_velocity_sd > 0.0) {
      variance += std::pow(cfg.course_velocity_sd / std::max(c.speed, 1e-3), 2);
    }
    if (cfg.course_accel_sd > 0.0) {
      manif::SE3d previous;
      double distance = 0.0;
      constexpr double window = 0.5;
      if (lioAt(c.t - window, previous, distance)) {
        const auto f0 = previous.rotation().col(0).eval();
        const auto f1 = L.rotation().col(0).eval();
        const double dyaw = std::remainder(
          std::atan2(f1.y(), f1.x()) - std::atan2(f0.y(), f0.x()), 2.0 * M_PI);
        variance += std::pow(cfg.course_accel_sd * c.speed * dyaw / window, 2);
      }
    }
    return variance;
  }

  template<class Reanchor>
  void handle(const UpdateResult & r, double t, bool notify, Reanchor reanchor)
  {
    r.accepted ? ++accepted : ++rejected;
    if (r.accepted) {
      consecutive_rejects_ = 0;
      last_fix_t = t;
    } else if (cfg.reinit_after > 0 && ++consecutive_rejects_ >= cfg.reinit_after) {
      reanchor();
      consecutive_rejects_ = 0;
      ++reanchors;
      last_fix_t = t;
      if (notify && on_reanchor) {on_reanchor(t);}
    }
    if (notify && on_update) {on_update(t, r);}
  }

  enum Kind { kIns, kFix, kInsHeading, kCourse, kNone };
  struct Observation
  {
    Kind kind{kNone};
    double t{0}, distance{0}, yaw{0}, course_variance{0};
    bool have_yaw{false};
    InsPose ins{0, manif::SE3d::Identity(), Matrix6d::Zero()};
    Fix fix{0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    Course course{0, 0, 0, 0};
    manif::SE3d L{manif::SE3d::Identity()};
  };
  struct Checkpoint
  {
    Se3Filter filter;
    long accepted, rejected, reanchors;
    double fix_t, heading_t, update_t, ins_t, ins_heading_t, distance;
    int rejects;
  };
  struct Applied { Observation observation; Checkpoint before; };
  std::deque<Applied> applied_;
  double retired_t_{-std::numeric_limits<double>::infinity()};
  static constexpr double rewind_s_ = 2.0;
  static constexpr size_t rewind_limit_ = 512;

  Checkpoint checkpoint() const
  {
    return {filter, accepted, rejected, reanchors, last_fix_t, last_heading_t,
      last_update_t_, last_ins_used_t_, last_ins_heading_used_t_,
      last_update_distance_, consecutive_rejects_};
  }
  void restore(const Checkpoint & s)
  {
    filter = s.filter;
    accepted = s.accepted; rejected = s.rejected; reanchors = s.reanchors;
    last_fix_t = s.fix_t; last_heading_t = s.heading_t; last_update_t_ = s.update_t;
    last_ins_used_t_ = s.ins_t; last_ins_heading_used_t_ = s.ins_heading_t;
    last_update_distance_ = s.distance; consecutive_rejects_ = s.rejects;
  }
  static bool earlier(const Observation & a, const Observation & b)
  {
    return a.t < b.t || (a.t == b.t && a.kind < b.kind);
  }

  void assimilate(const Observation & e)
  {
    // Never assimilate data against a newer posterior. Rewind from immediately
    // before its insertion point, including bias, adaptation, gates and clocks.
    if (e.t <= retired_t_ || (!applied_.empty() &&
        applied_.back().observation.t - e.t > rewind_s_)) {
      ++late_dropped;
      return;
    }
    if (!filter.initialized()) {
      const auto before = checkpoint();
      apply(e, true);
      if (filter.initialized()) {applied_.push_back({e, before});}
      return;  // waiting-for-heading caches own unseeded observations
    }
    auto at = std::lower_bound(applied_.begin(), applied_.end(), e,
      [](const Applied & a, const Observation & b) {return earlier(a.observation, b);});
    if (at != applied_.end() && at->observation.t == e.t && at->observation.kind == e.kind) {
      ++duplicate_dropped;
      return;  // one observation per source stamp; separate sources remain independent
    }
    if (at == applied_.end()) {
      applied_.push_back({e, checkpoint()});
      apply(e, true);
    } else {
      ++rewinds;
      const Se3Filter live_output = filter;
      std::vector<Observation> replay;
      for (auto i = at; i != applied_.end(); ++i) {replay.push_back(i->observation);}
      restore(at->before);
      applied_.erase(at, applied_.end());
      applied_.push_back({e, checkpoint()});
      apply(e, true);
      for (const auto & old : replay) {
        applied_.push_back({old, checkpoint()});
        apply(old, false);  // callbacks are arrival notifications, never replayed
      }
      // Published history cannot be rewound. Blend the corrected estimate on
      // the next LIO tick from the output the consumer has actually seen.
      filter.restoreOutputFrom(live_output);
    }
    while (applied_.size() > rewind_limit_ || (!applied_.empty() &&
        applied_.back().observation.t - applied_.front().observation.t > rewind_s_)) {
      retired_t_ = applied_.front().observation.t;
      applied_.pop_front();
    }
  }

  void process()
  {
    while (true) {
      Kind k = kNone;
      double t = std::numeric_limits<double>::infinity();
      auto consider = [&](bool on, const auto & b, Kind kind) {
          if (on && !b.empty() && b.front().t < t) {t = b.front().t; k = kind;}
        };
      consider(cfg.use_ins_pose, ins_, kIns);
      consider(cfg.use_gnss, fix_, kFix);
      consider(cfg.use_ins_heading, ins_hdg_, kInsHeading);
      consider(cfg.use_course, course_, kCourse);
      if (k == kNone || hist_.empty() || t > hist_.back().t) {return;}
      Observation e;
      e.kind = k; e.t = t;
      switch (k) {
        case kIns: e.ins = ins_.front(); ins_.pop_front(); break;
        case kFix: e.fix = fix_.front(); fix_.pop_front(); break;
        case kInsHeading: e.course = ins_hdg_.front(); ins_hdg_.pop_front(); break;
        default: e.course = course_.front(); course_.pop_front(); break;
      }
      if (!lioAt(t, e.L, e.distance)) {
        ++late_dropped;
        if (k == kFix && on_gnss_gate) on_gnss_gate(e.fix, manif::SE3d::Identity(), UpdateResult{});
        continue;
      }
      e.have_yaw = headingNear(t, e.yaw);
      if (k == kCourse) {e.course_variance = courseVariance(e.course, e.L);}
      assimilate(e);
    }
  }

  void apply(const Observation & e, bool notify)
  {
    const auto k = e.kind;
    const double t = e.t, distance = e.distance;
    const auto & ins = e.ins;
    const auto & fix = e.fix;
    const auto & c = e.course;
    const auto & L = e.L;
    if (!filter.initialized()) {
      if (k == kIns) {
        filter.initialize(ins.pose, L, ins.R);
      } else if (k == kFix) {
        const Matrix6d R = seedR(fixCovariance(fix));
        if (e.have_yaw) {
          filter.initializePositionHeading(fix.p, e.yaw, L, R);
        } else if (!cfg.use_course && !cfg.use_ins_heading) {
          filter.initializePosition(fix.p, L, R);
        } else {
          if (cfg.defer_position_seed) {push(seed_fix_, fix);}
          return;  // wait for a heading: a wrongly seeded yaw is not recoverable
        }
      } else {
        return;
      }
      if (!filter.initialized()) {return;}
      last_update_t_ = last_fix_t = last_heading_t = t;
      last_update_distance_ = distance;
      seed_fix_.clear();
      seed_course_.clear();
      seed_ins_hdg_.clear();
      if (notify && on_seed) {on_seed(t);}
      return;
    }

    filter.predict(std::max(0.0, t - last_update_t_), L,
      std::max(0.0, distance - last_update_distance_));
    last_update_t_ = std::max(last_update_t_, t);
    last_update_distance_ = std::max(last_update_distance_, distance);
    // INS primary: raw fixes are the fallback, and a heading from the same
    // solution as an INS pose would count it twice.
    const bool ins_live = cfg.use_ins_pose && t - last_ins_used_t_ < 1.0;
    switch (k) {
      case kIns:
        if (filter.insBiasEnabled()) {
          // A biased source must never hard-reset the pose into its own datum.
          const auto r = filter.updateInsBias(ins.pose, L, ins.R);
          r.accepted ? ++accepted : ++rejected;
          if (r.accepted) {last_fix_t = t; consecutive_rejects_ = 0;}
          if (notify && on_update) {on_update(t, r);}
        } else {
          handle(filter.update(ins.pose, L, ins.R), t, notify, [&] {filter.initialize(ins.pose, L, ins.R);});
        }
        last_ins_used_t_ = t;
        break;
      case kFix:
        if (notify && on_gnss_gate) {
          // Never feed the qualification update back into the estimator.
          // Robust weighting may accept glitches, so qualification retains
          // the configured hard innovation gate on this disposable copy.
          on_gnss_gate(fix, L, gnssGate(fix, L));
        }
        if (!ins_live || filter.insBiasEnabled()) {
          const Eigen::Matrix3d R = fixCovariance(fix);
          handle(filter.updatePosition(fix.p, L, R), t, notify,
            [&] {filter.initializePosition(fix.p, L, seedR(R));});
        }
        break;
      case kInsHeading:
        if (!ins_live && filter.updateHeading(
            c.yaw, L, std::pow(std::max(cfg.ins_heading_sd_min, c.sd), 2)).accepted)
        {
          last_heading_t = last_ins_heading_used_t_ = t;
        }
        break;
      default:
        // Course only when no INS heading is flowing: they measure the same yaw.
        if (!ins_live && t - last_ins_heading_used_t_ >= 1.0 &&
          c.speed > cfg.heading_min_speed &&
          filter.updateHeading(
            c.yaw + cfg.heading_offset, L, e.course_variance).accepted)
        {
          last_heading_t = t;
        }
        break;
    }
  }

  struct LioSample
  {
    double t;
    manif::SE3d pose;
    double distance;  // cumulative metres, interpolated with the pose
  };
  std::deque<LioSample> hist_;
  std::deque<Fix> fix_;
  std::deque<Fix> seed_fix_;
  std::deque<InsPose> ins_;
  std::deque<Course> ins_hdg_, course_;
  std::deque<Course> seed_ins_hdg_, seed_course_;
  double last_update_t_{0.0}, last_ins_used_t_{-1e18}, last_ins_heading_used_t_{-1e18};
  double last_update_distance_{0.0};
  int consecutive_rejects_{0};
};

}  // namespace se3_global_fusion
