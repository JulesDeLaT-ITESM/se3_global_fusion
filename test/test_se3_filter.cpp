// Self-check for Se3Filter. No framework: assert only, run the binary.
//
// Frame algebra under test:
//   truth(s) = T_map_base(s)                              vehicle body in map
//   lio(s)   = T_map_odom^-1 * truth(s) * T_base_liobody  what Leg-KILO reports
//   sbg(s)   = truth(s) * T_base_sbgbody                  what the Ellipse-D reports
//   E        = T_base_liobody^-1 * T_base_sbgbody         the body extrinsic
// so that sbg = T_map_odom * lio * E, which is the model the filter implements.
#include <cassert>
#include <cmath>
#include <cstdio>

#include "se3_global_fusion/se3_filter.hpp"
#include "se3_global_fusion/fusion_core.hpp"
#include "se3_global_fusion/lio_guard.hpp"
#include "se3_global_fusion/output_guard.hpp"

using namespace se3_global_fusion;

int main()
{
  // Restart into a translated/rotated raw odom frame preserves trajectory and TF.
  {
    LioGuard guard;
    guard.jump_m = 20.0;
    manif::SE3d out;
    auto pose = [](double x) {return manif::SE3d(Eigen::Vector3d(x, 0, 0), Eigen::Quaterniond::Identity());};
    assert(guard.accept(1.0, pose(100), out) == LioGuard::Accepted);
    assert(guard.accept(1.1, pose(101), out) == LioGuard::Accepted);
    assert(guard.accept(1.1, pose(0), out) == LioGuard::Old);
    const manif::SE3d frame(Eigen::Vector3d(102, 0, 0), Eigen::Quaterniond(Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ())));
    assert(guard.accept(1.2, frame.inverse() * pose(102), out) == LioGuard::Rebased);
    assert((out.translation() - pose(102).translation()).norm() < 1e-9);
    assert(guard.accept(1.3, frame.inverse() * pose(103), out) == LioGuard::Accepted);
    assert((out.translation() - pose(103).translation()).norm() < 1e-9);
    assert((guard.rebase() * frame.inverse() * pose(103)).isApprox(out, 1e-9));
    LioGuard off;
    off.accept(1.0, pose(100), out);
    assert(off.accept(1.1, pose(0), out) == LioGuard::Accepted);
    assert(out.translation().norm() == 0.0);
  }
  // A large alignment recovery must not clamp 30 m/s vehicle motion.
  {
    OutputGuard guard, off;
    guard.speed = 3.0; guard.acceleration = 2.0;
    Eigen::Vector3d prev = Eigen::Vector3d::Zero(), velocity = Eigen::Vector3d::Zero();
    for (int i = 0; i <= 500; ++i) {
      const double t = i * .1;
      const manif::SE3d L(Eigen::Vector3d(30*t, 0, 0), Eigen::Quaterniond::Identity());
      const manif::SE3d target(Eigen::Vector3d(0, 0, i < 10 ? 0 : 25), Eigen::Quaterniond::Identity());
      assert((off.apply(t, L, target).coeffs() - target.coeffs()).norm() == 0.0);
      const Eigen::Vector3d p = (guard.apply(t, L, target) * L).translation();
      assert(std::abs(p.x() - 30*t) < 1e-8);
      if (i) {
        const Eigen::Vector3d v = (p - prev) / .1 - Eigen::Vector3d(30, 0, 0);
        assert(v.norm() <= 3.0 + 1e-8);
        assert((v - velocity).norm() / .1 <= 2.0 + 1e-6);
        velocity = v;
      }
      prev = p;
    }
    assert(std::abs(prev.z() - 25) < 1e-6);
    assert(guard.lag() == 0.0);
  }

  // 3D correction bounds at a rotating/moving LIO pivot, irregular ticks,
  // stopped/reversed clocks, and a five-second output pause. Rotation is direct.
  {
    OutputGuard guard;
    guard.speed = guard.acceleration = 1;
    const auto I = manif::SE3d::Identity();
    auto previous = guard.apply(0, I, I);
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    double t = 0;
    for (int i = 1; i <= 1800; ++i) {
      const double dt = i == 40 ? 5.0 : (i % 2 ? .08 : .12);
      t += dt;
      const manif::SE3d L(Eigen::Vector3d(30*t, 3*std::sin(t), t),
        Eigen::Quaterniond(Eigen::AngleAxisd(.01*t, Eigen::Vector3d::UnitZ())));
      const manif::SE3d target(Eigen::Vector3d(40, -40, 80),
        Eigen::Quaterniond(Eigen::AngleAxisd(.002*t, Eigen::Vector3d::UnitZ())));
      const auto output = guard.apply(t, L, target);
      const Eigen::Vector3d step = (output*L).translation() - (previous*L).translation();
      const Eigen::Vector3d v = step/dt;
      assert(v.norm() <= 1+1e-7);
      if (dt <= .15) assert((v-velocity).norm()/dt <= 1+1e-6);
      else assert(step.norm() <= .1+1e-8);
      assert(((output*L).quat().coeffs()-(target*L).quat().coeffs()).norm() < 1e-9);
      assert((guard.apply(t, L, target).coeffs()-output.coeffs()).norm() == 0);
      assert((guard.apply(t-1, L, target).coeffs()-output.coeffs()).norm() == 0);
      assert((guard.apply(std::numeric_limits<double>::quiet_NaN(), L, target).coeffs()-output.coeffs()).norm() == 0);
      previous = output; velocity = v;
    }
    // A fixed 98 m target settles within the plan's 110 s budget at 1/1.
    OutputGuard stationary;
    stationary.speed = stationary.acceleration = 1;
    stationary.apply(0, I, I);
    const manif::SE3d target(Eigen::Vector3d(0, 0, 98), Eigen::Quaterniond::Identity());
    OutputRecovery recovery;
    recovery.enabled = true;
    bool settled = false;
    for (int k = 1; k <= 1100; ++k) {
      const auto output = stationary.apply(k*.1, I, target);
      recovery.update(k*.1, target.translation()-output.translation());
      if (k == 1) assert(recovery.converging());
      if (k > 20 && !recovery.converging()) settled = true;
    }
    assert(settled && stationary.lag() < .5);
  }
  // Exact disabled identity for either zero limit, including orientation and
  // irregular times; invalid configuration fails at startup.
  {
    for (auto limits : {std::pair<double,double>{0,0}, {0,1}, {1,0}}) {
      OutputGuard guard;
      guard.speed = limits.first; guard.acceleration = limits.second;
      guard.validate();
      for (double t : {0., 1., 1., -1., 30.}) {
        const auto T = manif::SE3d(Eigen::Vector3d(t, 2*t, -t),
          Eigen::Quaterniond(Eigen::AngleAxisd(.1*t, Eigen::Vector3d::UnitY())));
        assert((guard.apply(t, T, T).coeffs().array() == T.coeffs().array()).all());
      }
    }
    for (double bad : {-1., std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
      for (int field = 0; field < 5; ++field) {
        bool threw = false;
        try {
          OutputGuard g; OutputRecovery r; r.enabled = true;
          if (field == 0) g.speed = bad;
          if (field == 1) g.acceleration = bad;
          if (field == 2) r.offset_m = bad;
          if (field == 3) r.confirm_s = bad;
          if (field == 4) r.max_std_m = bad;
          g.validate(); r.validate();
        } catch (const std::invalid_argument &) { threw = true; }
        assert(threw);
      }
    }
    OutputRecovery disabled;
    disabled.validate();
    assert(!disabled.update(100, Eigen::Vector3d(98,0,0)));
    assert(std::string(disabled.mode(100)) == "disabled");
    disabled.offset_m = 50;
    bool threw = false;
    try { disabled.validate(); } catch (const std::invalid_argument &) { threw = true; }
    assert(threw);
  }
  // Convergence warning has a two-second clear dwell, and does not clear just
  // because the sensors recover. Re-enter immediately above 0.5 m.
  {
    OutputRecovery r; r.enabled = true;
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    r.update(0, zero); assert(std::string(r.mode(0)) == "tracking");
    r.update(1, Eigen::Vector3d(0,0,.51)); assert(r.converging());
    r.update(2, Eigen::Vector3d(0,0,.5)); assert(r.converging());
    r.update(3.99, zero); assert(r.converging());
    r.update(4, zero); assert(!r.converging());
    r.update(5, Eigen::Vector3d(1,2,3)); assert(r.converging());
    assert(r.expectedSettleTime(1,1) > r.lag_xyz.norm());
  }
  // One table covers the complete qualification guard. The moving local
  // sensor includes a lever arm; motion is compared over the whole interval.
  {
    const Eigen::Vector3d lag(0,0,98), zero = Eigen::Vector3d::Zero();
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto sample = [&](OutputRecovery & r, double t, int failure = 0) {
      Eigen::Vector3d local(t, .1*t, .2*t), gnss = rotation*local;
      Eigen::Vector3d sd = Eigen::Vector3d::Constant(.2);
      if (failure == 4) sd.z() = 0;
      if (failure == 5) sd.z() = 1.01;
      if (failure == 6) sd.z() = std::numeric_limits<double>::quiet_NaN();
      if (failure == 7) gnss.z() += 1.01;  // coherent-looking position, incompatible increment
      if (failure == 10) sd.z() = -1;
      if (failure == 11) sd.z() = std::numeric_limits<double>::infinity();
      r.received(t);
      r.observe(failure == 3 ? t+.51 : (failure == 13 ? t-.01 : t), t, failure != 1, failure != 2,
        failure == 8 ? 9.01 : (failure == 12 ? std::numeric_limits<double>::quiet_NaN() : 0.),
        sd, gnss, local, rotation);
      if (failure == 9) r.observe(t, t, true, true, 0, sd, gnss, local, rotation);
    };
    for (int failure = 0; failure <= 13; ++failure) {
      OutputRecovery r; r.enabled = true; r.offset_m = 50; r.validate();
      r.received(0); r.update(30, lag);
      for (int k = 0; k <= 50; ++k) {
        const double t = 30+k*.1;
        sample(r, t, k == 25 ? failure : 0);
        const bool snap = r.update(t, lag);
        assert(snap == (failure == 0 && k == 50));
      }
      assert(r.reanchor_count == (failure == 0 ? 1u : 0u));
      if (failure) {
        for (int k = 51; k <= 80; ++k) { sample(r, 30+k*.1); r.update(30+k*.1, lag); }
        assert(r.reanchor_count == 1);  // failure resets dwell, never permanently locks recovery
      }
      const auto count = r.reanchor_count;
      for (int k = 81; k <= 220; ++k) { sample(r, 30+k*.1); r.update(30+k*.1, lag); }
      assert(r.reanchor_count == count);  // no repeated snaps with unresolved lag
      for (int k = 221; k <= 340; ++k) { sample(r, 30+k*.1); r.update(30+k*.1, zero); }
      r.update(94, lag); // a new >=30 s outage, after 10 s healthy low lag
      for (int k = 0; k <= 50; ++k) { sample(r, 94+k*.1); r.update(94+k*.1, lag); }
      assert(r.reanchor_count == 2);
      assert(std::string(r.mode(99)) == "reanchored");
      assert(r.reanchor_stamp == 99 && r.reanchor_jump_m == 98 && r.lag_xyz.norm() == 0);
    }
    // No outage, a short outage, short bursts, fewer than ten distinct fixes,
    // or a lag at the threshold must not snap.
    for (double outage : {0., 29.9, 30.}) {
      OutputRecovery r; r.enabled = true; r.offset_m = 50;
      r.received(0);
      for (int k = 0; k <= 60; ++k) {
        const double t = outage+k*.1;
        sample(r, t);
        assert(!r.update(t, outage == 30 ? Eigen::Vector3d(0,0,50) : lag));
      }
    }
    OutputRecovery few; few.enabled = true; few.offset_m = 50; few.confirm_s = .1;
    few.received(0); few.update(30, lag);
    for (int k = 0; k < 9; ++k) { sample(few, 30+k*.1); assert(!few.update(30+k*.1, lag)); }
    // A recovered episode that never needed a snap cannot authorize a later
    // unrelated jump. A fresh GNSS outage is needed to arm it again.
    OutputRecovery expired; expired.enabled = true; expired.offset_m = 50;
    expired.received(0); expired.tick(30);
    for (int k = 0; k <= 150; ++k) { sample(expired, 30+k*.1); assert(!expired.update(30+k*.1, zero)); }
    for (int k = 151; k <= 220; ++k) { sample(expired, 30+k*.1); assert(!expired.update(30+k*.1, lag)); }
    expired.tick(82);
    for (int k = 0; k <= 50; ++k) { sample(expired, 82+k*.1); expired.update(82+k*.1, lag); }
    assert(expired.reanchor_count == 1);
    // Snap resets limiter history; post-snap corrections start from rest.
    OutputGuard g; g.speed = g.acceleration = 1;
    const auto I = manif::SE3d::Identity();
    const manif::SE3d target(lag, Eigen::Quaterniond::Identity());
    g.apply(0, I, I); g.apply(1, I, target); g.reset(1, target);
    assert(g.velocity().norm() == 0 && g.lag() == 0);
    const manif::SE3d next(lag+Eigen::Vector3d(0,0,1), Eigen::Quaterniond::Identity());
    assert((g.apply(1.1, I, next).translation()-lag).norm() <= .01+1e-10);
  }
  // A qualifying large offset produces exactly one publication-only snap.
  {
    const auto I = manif::SE3d::Identity();
    const manif::SE3d target(Eigen::Vector3d(0,0,98), Eigen::Quaterniond::Identity());
    Se3Filter filter; filter.initialize(target, I, Matrix6d::Identity());
    const auto before = filter.alignment(); const Matrix6d covariance = filter.covariance();
    OutputGuard g; g.speed = g.acceleration = 1; g.apply(0, I, I);
    OutputRecovery r; r.enabled = true; r.offset_m = 50; r.received(0); r.tick(30);
    for (int k = 0; k <= 50; ++k) {
      const double t = 30+k*.1;
      r.received(t);
      r.observe(t, t, true, true, 0, Eigen::Vector3d::Ones()*.2,
        target.translation(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
      auto output = g.apply(t, I, filter.alignment());
      if (r.update(t, filter.alignment().translation()-output.translation())) {
        assert(k == 50);
        output = filter.alignment(); g.reset(t, output);
        assert((output.translation()-target.translation()).norm() <= 1e-6);
      }
      assert((filter.alignment().coeffs().array() == before.coeffs().array()).all());
      assert((filter.covariance().array() == covariance.array()).all());
    }
    assert(r.reanchor_count == 1 && g.velocity().norm() == 0);
    assert((g.apply(35.1, I, target).coeffs().array() == target.coeffs().array()).all());
  }
  // Installing the GNSS observer, even with INS primary and robust weighting,
  // cannot alter any estimator state/covariance or legacy output. It hard-gates
  // a GNSS glitch instead of accepting the robust update as qualification.
  {
    FusionCore observed, plain;
    int checks = 0, rejected = 0;
    observed.on_gnss_gate = [&](const Fix &, const manif::SE3d &, const UpdateResult & r) {
      ++checks; if (!r.accepted) ++rejected;
    };
    const auto I = manif::SE3d::Identity();
    for (auto * c : {&observed, &plain}) {
      c->cfg.use_ins_pose = true;
      c->filter.setRobustK(2);
      c->filter.setInsBiasStd(.02);
      c->filter.setOutputBlendDuration(2);
      c->addLio(0, I); c->addIns({0, I, Matrix6d::Identity()*.01});
    }
    for (int k = 1; k <= 100; ++k) {
      for (auto * c : {&observed, &plain}) {
        c->addLio(k*.1, I);
        c->addIns({k*.1, I, Matrix6d::Identity()*.01});
        c->addFix({k*.1, Eigen::Vector3d(k == 50 ? 100 : .01,0,0), Eigen::Vector3d::Constant(.1)});
      }
      assert((observed.filter.alignment().coeffs().array() == plain.filter.alignment().coeffs().array()).all());
      assert((observed.filter.covariance().array() == plain.filter.covariance().array()).all());
      assert((observed.filter.insBias().array() == plain.filter.insBias().array()).all());
      assert((observed.filter.augmentedCovariance().array() == plain.filter.augmentedCovariance().array()).all());
      assert((observed.filter.publishedAlignment().coeffs().array() == plain.filter.publishedAlignment().coeffs().array()).all());
    }
    assert(checks == 100 && rejected == 1);
    // A target moved by another source after GNSS qualification must fail the
    // publication-time recheck, even if the old fix is still fresh.
    plain.filter.initialize(manif::SE3d(Eigen::Vector3d(100,0,0), Eigen::Quaterniond::Identity()),
      I, Matrix6d::Identity()*.01);
    assert(!plain.gnssGate({10, Eigen::Vector3d::Zero(), Eigen::Vector3d::Constant(.1)}, I).accepted);

  }

  // Vehicle motion: 10 m along +x, 2 m climb, 30 deg yaw.
  auto truth = [](double s) {
      return manif::SE3d(
        Eigen::Vector3d(10.0 * s, 0.0, 2.0 * s),
        Eigen::Quaterniond(Eigen::AngleAxisd(0.5236 * s, Eigen::Vector3d::UnitZ())));
    };

  // Map origin sits kilometres away, as it does with UTM-projected SBG output,
  // and the two sensor bodies differ by a 180 deg yaw -- the mismatch that made
  // every update on the Porsche bag get gated.
  const manif::SE3d T_map_odom_true(
    Eigen::Vector3d(4200.0, -3600.0, 31.0),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ())));
  const manif::SE3d T_base_liobody(
    Eigen::Vector3d(0.35, -0.12, 0.90),
    Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ())));
  const manif::SE3d T_base_sbgbody(
    Eigen::Vector3d(-0.20, 0.05, 0.40),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ())));

  auto lio = [&](double s) {return T_map_odom_true.inverse() * truth(s) * T_base_liobody;};
  auto sbg = [&](double s) {return truth(s) * T_base_sbgbody;};
  const manif::SE3d E = T_base_liobody.inverse() * T_base_sbgbody;

  // What the filter publishes is the Leg-KILO body expressed in map.
  auto expected = [&](double s) {return truth(s) * T_base_liobody;};

  Se3Filter f;
  f.setProcessNoise(Matrix6d::Identity() * 1e-6);
  f.setExtrinsic(E);
  f.initialize(sbg(0.0), lio(0.0), Matrix6d::Identity() * 0.01);

  for (int k = 1; k <= 100; ++k) {
    const double s = k / 100.0;
    f.predict(0.01, lio(s));
    const UpdateResult r = f.update(sbg(s), lio(s), Matrix6d::Identity() * 0.04);
    assert(r.accepted && "consistent measurement must pass the NIS gate");
    assert(r.residual.norm() < 1e-6 && "residual must stay at noise level");
  }

  const manif::SE3d est = f.vehiclePose(lio(1.0));
  const Eigen::Vector3d err = est.translation() - expected(1.0).translation();
  assert(err.norm() < 1e-6);
  assert(std::abs(est.translation().z() - expected(1.0).translation().z()) < 1e-6 &&
    "Z must be preserved");
  assert(f.covariance().allFinite());
  assert(f.covariance().diagonal().minCoeff() > 0.0);

  // The recovered alignment must be the true one, not something that merely
  // fits the last sample.
  const Eigen::Vector3d align_err =
    f.alignment().translation() - T_map_odom_true.translation();
  assert(align_err.norm() < 1e-6 && "alignment must converge to T_map_odom");

  // An outlier 50 m away must be gated out and leave the state untouched.
  const manif::SE3d before = f.alignment();
  const UpdateResult bad = f.update(
    manif::SE3d(sbg(1.0).translation() + Eigen::Vector3d(50.0, 0, 0), sbg(1.0).quat()),
    lio(1.0), Matrix6d::Identity() * 0.04);
  assert(!bad.accepted);
  assert((f.alignment().translation() - before.translation()).norm() < 1e-12);

  // Ignoring a real extrinsic must NOT quietly look fine: with E left at
  // identity the same consistent data has to produce a large residual.
  Se3Filter g;
  g.setProcessNoise(Matrix6d::Identity() * 1e-6);
  g.initialize(sbg(0.0), lio(0.0), Matrix6d::Identity() * 0.01);
  g.predict(1.0, lio(1.0));
  const UpdateResult no_extrinsic = g.update(sbg(1.0), lio(1.0), Matrix6d::Identity() * 0.04);
  assert(no_extrinsic.residual.norm() > 1.0 && "identity E must not fit rotated bodies");

  // Position-only updates: the first 40 minutes of the Porsche bag have a GNSS
  // fix but no INS attitude, so the filter has to run on position alone. Start
  // with the alignment yaw off by 0.05 rad and check the fixes pull it back --
  // yaw only enters the position residual through the [t]x block, so this fails
  // if H is wrong.
  //
  // The map here is near (origin ~50 m away); the same run with the whole
  // world moved 5.5 km from the map origin follows and must match it exactly.
  const manif::SE3d T_map_odom_near(
    Eigen::Vector3d(42.0, -36.0, 3.0),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ())));
  auto lio_near = [&](double s) {return T_map_odom_near.inverse() * truth(s) * T_base_liobody;};
  const manif::SE3d skewed(
    T_map_odom_near.translation(),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.75, Eigen::Vector3d::UnitZ())));

  Se3Filter p;
  p.setProcessNoise(Matrix6d::Identity() * 1e-6);
  p.setExtrinsic(E);
  p.initialize(skewed * lio_near(0.0) * E, lio_near(0.0), Matrix6d::Identity() * 25.0);
  auto yaw_of = [](const manif::SE3d & t) {
      const Eigen::Quaterniond q = t.quat();
      return std::atan2(
        2.0 * (q.w() * q.z() + q.x() * q.y()),
        1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
    };
  const double yaw_err0 = std::abs(yaw_of(p.alignment()) - 0.7);

  long pos_accepted = 0;
  for (int k = 1; k <= 400; ++k) {
    const double s = k / 400.0;
    p.predict(0.0025, lio_near(s));
    const UpdateResult r =
      p.updatePosition(sbg(s).translation(), lio_near(s), Eigen::Matrix3d::Identity() * 0.04);
    pos_accepted += r.accepted;
  }
  const double yaw_err1 = std::abs(yaw_of(p.alignment()) - 0.7);
  assert(pos_accepted > 300 && "consistent position fixes must mostly pass the gate");
  assert(yaw_err1 < yaw_err0 && "position fixes over a turn must pull yaw in");
  const Eigen::Vector3d pos_err =
    p.vehiclePose(lio_near(1.0)).translation() - expected(1.0).translation();
  assert(pos_err.norm() < 0.5 && "position-only solution must track the fixes");
  assert(p.covariance().allFinite());
  assert(p.covariance().diagonal().minCoeff() > 0.0);

  // Identical run, map frame translated 5.5 km. The error lives at the vehicle,
  // so distance to the map origin must change nothing. With the error about the
  // origin it changed everything: that lever arm (29 km on the Porsche route)
  // is what made position fixes rotate the whole map.
  const Eigen::Vector3d D(4158.0, -3564.0, 28.0);
  const manif::SE3d far(D, Eigen::Quaterniond::Identity());
  Se3Filter pf;
  pf.setProcessNoise(Matrix6d::Identity() * 1e-6);
  pf.setExtrinsic(E);
  pf.initialize(far * skewed * lio_near(0.0) * E, lio_near(0.0), Matrix6d::Identity() * 25.0);
  long far_accepted = 0;
  for (int k = 1; k <= 400; ++k) {
    const double s = k / 400.0;
    pf.predict(0.0025, lio_near(s));
    far_accepted += pf.updatePosition(
      D + sbg(s).translation(), lio_near(s), Eigen::Matrix3d::Identity() * 0.04).accepted;
  }
  const double far_pos_err =
    (pf.vehiclePose(lio_near(1.0)).translation() - D - expected(1.0).translation()).norm();
  assert(far_accepted == pos_accepted && "map origin distance must not change gating");
  assert(std::abs(std::abs(yaw_of(pf.alignment()) - 0.7) - yaw_err1) < 1e-6 &&
    "map origin distance must not change yaw");
  assert(std::abs(far_pos_err - pos_err.norm()) < 1e-6 &&
    "map origin distance must not change position");

  // Heading aiding. Position fixes alone leave yaw wandering (that is the
  // measured failure on the Porsche bag), so the same skewed start is run again
  // with a heading measurement folded in and must end far closer in yaw.
  Se3Filter hh;
  hh.setProcessNoise(Matrix6d::Identity() * 1e-6);
  hh.setExtrinsic(E);
  hh.initialize(skewed * lio_near(0.0) * E, lio_near(0.0), Matrix6d::Identity() * 25.0);
  long yaw_accepted = 0;
  for (int k = 1; k <= 400; ++k) {
    const double s = k / 400.0;
    hh.predict(0.0025, lio_near(s));
    hh.updatePosition(sbg(s).translation(), lio_near(s), Eigen::Matrix3d::Identity() * 0.04);
    // The filter predicts the heading of X*L*E, i.e. the frame the Ellipse-D
    // reports in -- not Leg-KILO's body, which on this rig is 180 deg away. A
    // GNSS heading refers to the same frame E maps to, so that is the one to
    // measure here; feeding the LIO body's heading instead puts a pi residual
    // in and spins the map.
    const Eigen::Vector3d f = sbg(s).rotation() * Eigen::Vector3d::UnitX();
    const UpdateResult r =
      hh.updateHeading(std::atan2(f.y(), f.x()), lio_near(s), std::pow(0.0175, 2));
    yaw_accepted += r.accepted;
  }
  const double yaw_err_aided = std::abs(yaw_of(hh.alignment()) - 0.7);
  assert(yaw_accepted > 300 && "consistent heading must pass the gate");
  assert(yaw_err_aided < 0.2 * yaw_err0 && "heading aiding must pull yaw in hard");
  assert(yaw_err_aided < yaw_err1 && "heading must beat position-only on yaw");
  assert(hh.covariance().allFinite());
  assert(hh.covariance().diagonal().minCoeff() > 0.0);

  // A heading 90 deg out is an outlier, not a reason to spin the map.
  const manif::SE3d before_yaw = hh.alignment();
  const UpdateResult bad_yaw =
    hh.updateHeading(yaw_of(hh.alignment()) + 1.5708, lio_near(1.0), std::pow(0.0175, 2));
  assert(!bad_yaw.accepted && "a 90 deg heading outlier must be gated");
  assert(
    (hh.alignment().quat().coeffs() - before_yaw.quat().coeffs()).norm() < 1e-12 &&
    "a gated heading must leave the state untouched");

  // Distance random walk: exact additive covariance, no growth at rest, and
  // no state motion. The legacy two-argument call retains time-only behaviour.
  {
    Se3Filter d;
    const auto I = manif::SE3d::Identity();
    d.initialize(I, I, Matrix6d::Identity());
    d.setProcessNoise(Matrix6d::Zero());
    d.setDistanceProcessNoise(Matrix6d::Identity() * 0.02);
    d.predict(60.0, I, 0.0);
    assert((d.covariance() - Matrix6d::Identity()).norm() < 1e-12);
    d.predict(1.0, I, 3.0);
    assert((d.covariance() - Matrix6d::Identity() * 1.06).norm() < 1e-12);
    d.setProcessNoise(Matrix6d::Identity() * 0.01);
    d.predict(2.0, I, 4.0);
    assert((d.covariance() - Matrix6d::Identity() * 1.16).norm() < 1e-12);
    d.predict(1.0, I);
    assert((d.covariance() - Matrix6d::Identity() * 1.17).norm() < 1e-12);
    assert(d.alignment().log().coeffs().norm() < 1e-12);
  }
  // A closed path during an outage must count travel, not endpoint displacement.
  // The history is deliberately shorter than the outage. Late/duplicate
  // measurements and rejected LIO samples must not charge distance twice.
  {
    FusionCore c;
    c.cfg.use_ins_pose = true;
    c.cfg.history_s = 1.1;
    c.filter.setProcessNoise(Matrix6d::Zero());
    Matrix6d Qd = Matrix6d::Zero();
    Qd(0, 0) = 0.2;
    c.filter.setDistanceProcessNoise(Qd);
    auto pose = [](double x, double y) {
        return manif::SE3d(Eigen::Vector3d(x, y, 0), Eigen::Quaterniond::Identity());
      };
    c.addLio(0.0, pose(0, 0));
    c.addIns({0.0, pose(0, 0), Matrix6d::Zero()});
    c.addLio(1.0, pose(1, 0));
    c.addLio(2.0, pose(1, 1));
    c.addLio(3.0, pose(0, 1));
    c.addLio(4.0, pose(0, 0));
    c.addCourse({3.5, 0, 1, 0});  // below speed gate, predict only
    assert(std::abs(c.filter.covariance()(0, 0) - 0.7) < 1e-12);
    c.addCourse({4.0, 0, 1, 0});
    assert(std::abs(c.filter.covariance()(0, 0) - 0.8) < 1e-12);
    c.addCourse({3.5, 0, 1, 0});
    c.addCourse({4.0, 0, 1, 0});
    assert(!c.addLio(3.8, pose(100, 100)));
    c.addLio(5.0, pose(1, 0));
    c.addCourse({5.0, 0, 1, 0});
    assert(std::abs(c.filter.covariance()(0, 0) - 1.0) < 1e-12);
    c.addLio(6.0, pose(1, 0));
    c.addCourse({6.0, 0, 1, 0});
    assert(std::abs(c.filter.covariance()(0, 0) - 1.0) < 1e-12);
  }

  // Course noise should reduce corrections when slip or velocity uncertainty
  // is enabled, while leaving INS heading updates unchanged.
  {
    auto course_step = [](double accel_sd, double velocity_sd, double speed, bool ins) {
        FusionCore c;
        c.cfg.use_ins_pose = true;
        c.cfg.use_ins_heading = ins;
        c.cfg.course_accel_sd = accel_sd;
        c.cfg.course_velocity_sd = velocity_sd;
        c.filter.setProcessNoise(Matrix6d::Zero());
        auto pose = [](double yaw) {
            return manif::SE3d(Eigen::Vector3d::Zero(),
              Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())));
          };
        c.addLio(0, pose(0));
        c.addIns({0, pose(0), Matrix6d::Identity() * 0.01});
        c.addLio(1.5, pose(0.1));
        c.addLio(2, pose(0.2));
        const Course heading{2, 0.3, 0.02, speed};
        if (ins) {c.addInsHeading(heading);} else {c.addCourse(heading);}
        return c.filter.alignment().log().coeffs()(5);
      };
    const double nominal = course_step(0, 0, 10, false);
    assert(nominal > 0.01);
    assert(course_step(0.5, 0, 10, false) < 0.1 * nominal);
    assert(course_step(0, 1.0, 6, false) < course_step(0, 1.0, 10, false));
    assert(std::abs(course_step(0.5, 1, 10, true) - course_step(0, 0, 10, true)) < 1e-12);
  }
  // Height scaling affects GNSS seed and updates, without changing XY noise.
  {
    FusionCore c;
    c.cfg.use_course = false;
    c.cfg.gnss_z_r_scale = 3;
    c.addLio(0, manif::SE3d::Identity());
    c.addFix({0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones()});
    assert(std::abs(c.filter.covariance()(2, 2) - 9.0) < 1e-12);
    assert(std::abs(c.filter.covariance()(0, 0) - 1.0) < 1e-12);
    c.filter.setProcessNoise(Matrix6d::Zero());
    c.addLio(1, manif::SE3d::Identity());
    c.addFix({1, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones()});
    assert(std::abs(c.filter.covariance()(2, 2) - 4.5) < 1e-12);
  }

  // Startup pairing uses measurement stamps in either callback order. A raw
  // fix waiting for course must not block INS startup, and stale or slow course
  // must never seed a heading. Opting out preserves the legacy arrival behaviour.
  {
    const auto I = manif::SE3d::Identity();
    const Fix fix{1, Eigen::Vector3d(3, 4, 0), Eigen::Vector3d::Ones()};
    const Course course{1, 0.2, 0.02, 10};
    for (bool heading_first : {false, true}) {
      FusionCore c;
      c.cfg.defer_position_seed = true;
      c.addLio(0, I);
      c.addLio(2, I);
      if (heading_first) {c.addCourse(course); c.addFix(fix);}
      else {c.addFix(fix); c.addCourse(course);}
      assert(c.filter.initialized());
      assert((c.filter.vehiclePose(I).translation() - fix.p).norm() < 1e-12);
      assert(std::abs(c.filter.alignment().log().coeffs()(5) - course.yaw) < 1e-12);
      assert(c.last_fix_t == fix.t);
    }
    FusionCore legacy;
    legacy.addLio(0, I);
    legacy.addLio(2, I);
    legacy.addFix(fix);
    legacy.addCourse(course);
    assert(!legacy.filter.initialized());
    FusionCore c;
    c.cfg.defer_position_seed = true;
    c.cfg.use_ins_pose = true;
    c.addLio(0, I);
    c.addLio(2, I);
    c.addCourse({0, 0.2, 0.02, 10});
    c.addFix(fix);  // course too old
    c.addCourse({1, 0.2, 0.02, 0});  // course too slow
    assert(!c.filter.initialized());
    c.addIns({1.5, I, Matrix6d::Identity()});
    assert(c.filter.initialized() && c.last_fix_t == 1.5);
  }

  // Output blending must smooth hard resets without changing the estimator,
  // complete in finite time, and follow LIO during an outage. Test far from
  // the map origin with an extrinsic and overlapping translation/rotation.
  {
    Se3Filter smooth, direct;
    smooth.setOutputBlendDuration(2.0);
    for (auto * f : {&smooth, &direct}) {
      f->setExtrinsic(E);
      f->initialize(sbg(0), lio(0), Matrix6d::Identity());
      f->advanceOutput(0, lio(0));
    }
    const auto old = smooth.publishedAlignment();
    const auto target = manif::SE3d(Eigen::Vector3d(3, -2, 1),
      Eigen::Quaterniond(Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()))) * sbg(0);
    smooth.initialize(target, lio(0), Matrix6d::Identity() * 2);
    direct.initialize(target, lio(0), Matrix6d::Identity() * 2);
    smooth.advanceOutput(1, lio(0));
    assert((smooth.publishedAlignment().inverse() * old).log().coeffs().norm() < 1e-9);
    assert((smooth.alignment().inverse() * direct.alignment()).log().coeffs().norm() < 1e-9);
    assert((smooth.covariance() - direct.covariance()).norm() < 1e-12);
    smooth.advanceOutput(2, lio(0));
    assert((smooth.publishedAlignment().inverse() * old).log().coeffs().norm() > 0.1);
    const auto half = manif::SE3Tangentd(Vector6d(
      (direct.alignment() * old.inverse()).log().coeffs() * 0.5)).exp() * old;
    assert((smooth.publishedAlignment().inverse() * half).log().coeffs().norm() < 1e-8);
    // A second reset overlaps the first; both must reach the true target.
    smooth.initializePosition(target.translation() + Eigen::Vector3d(1, 0, 0),
      lio(0), Matrix6d::Identity());
    smooth.advanceOutput(2.1, lio(0));
    const auto at_21 = smooth.publishedAlignment();
    smooth.advanceOutput(2.1, lio(0));  // duplicate output stamp cannot advance it
    assert((smooth.publishedAlignment().inverse() * at_21).log().coeffs().norm() < 1e-9);
    smooth.advanceOutput(4.2, lio(1));
    assert((smooth.publishedAlignment().coeffs() - smooth.alignment().coeffs()).norm() == 0.0);
    smooth.advanceOutput(65, lio(1));
    assert((smooth.publishedAlignment().coeffs() - smooth.alignment().coeffs()).norm() == 0.0);
    assert((smooth.publishedAlignment().inverse() * smooth.alignment()).log().coeffs().norm() < 1e-9);
    assert((smooth.vehiclePose(lio(1)).inverse() * (smooth.alignment() * lio(1)))
      .log().coeffs().norm() < 1e-9);
  }
  // Translating the map origin must not change a blended vehicle trajectory.
  // The estimate and covariance also remain identical to a direct-output EKF
  // under ordinary accepted updates (not just the hard-reset path above).
  {
    Se3Filter near, far, raw;
    near.setOutputBlendDuration(0.8);
    far.setOutputBlendDuration(0.8);
    const auto shift_map = manif::SE3d(Eigen::Vector3d(30000, -20000, 300),
      Eigen::Quaterniond::Identity());
    const auto I = manif::SE3d::Identity();
    near.initialize(I, I, Matrix6d::Identity());
    raw.initialize(I, I, Matrix6d::Identity());
    far.initialize(shift_map, I, Matrix6d::Identity());
    for (int k = 1; k <= 50; ++k) {
      const double t = k * 0.07;
      const auto L = truth(t * 0.1);
      const auto z = manif::SE3d(Eigen::Vector3d(0.1 * std::sin(t), 0.1 * t, 0.02),
        Eigen::Quaterniond(Eigen::AngleAxisd(0.01 * t, Eigen::Vector3d::UnitZ()))) * L;
      for (auto * f : {&near, &far, &raw}) {f->predict(0.07, L);}
      assert(near.update(z, L, Matrix6d::Identity()).accepted);
      assert(raw.update(z, L, Matrix6d::Identity()).accepted);
      assert(far.update(shift_map * z, L, Matrix6d::Identity()).accepted);
      for (auto * f : {&near, &far, &raw}) {f->advanceOutput(t, L);}
      assert((near.alignment().inverse() * raw.alignment()).log().coeffs().norm() < 1e-10);
      assert((near.covariance() - raw.covariance()).norm() < 1e-12);
      assert(((shift_map * near.vehiclePose(L)).inverse() * far.vehiclePose(L))
        .log().coeffs().norm() < 1e-7);
    }
    // Disabling/re-enabling starts from the current estimate, not a stale queue.
    near.setOutputBlendDuration(0);
    assert((near.publishedAlignment().inverse() * near.alignment()).log().coeffs().norm() < 1e-10);
    near.setOutputBlendDuration(0.8);
    assert((near.publishedAlignment().inverse() * near.alignment()).log().coeffs().norm() < 1e-10);
  }
  // A 60 s prediction interval must not bypass the output transition. The
  // core advances publication on LIO ticks even with no GNSS/course callbacks.
  {
    FusionCore c;
    c.cfg.use_course = false;
    c.filter.setOutputBlendDuration(1.0);
    const auto I = manif::SE3d::Identity();
    c.addLio(0, I);
    c.addFix({0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones()});
    c.addLio(60, I);
    c.addFix({60, Eigen::Vector3d(1, 0, 0), Eigen::Vector3d::Ones()});
    const double corrected = c.filter.alignment().translation().x();
    assert(corrected > 0.4);
    c.addLio(60.1, I);
    assert(c.filter.vehiclePose(I).translation().norm() < 1e-12);
    c.addLio(60.6, I);
    assert(std::abs(c.filter.vehiclePose(I).translation().x() - 0.5 * corrected) < 1e-9);
    c.addLio(61.2, I);
    assert(std::abs(c.filter.vehiclePose(I).translation().x() - corrected) < 1e-9);
    assert(!c.addLio(60.5, I));
  }

  // Bias state learns the datum without moving a stationary vehicle; both
  // source dropout and return preserve pose, with a PSD joint covariance.
  {
    Se3Filter f;
    f.setInsBiasStd(.02);
    f.setProcessNoise(Matrix6d::Identity() * 1e-5);
    const auto I = manif::SE3d::Identity();
    const Eigen::Vector3d bias(.8, -.5, .3);
    const manif::SE3d ins(bias, Eigen::Quaterniond::Identity());
    f.initialize(I, I, Matrix6d::Identity() * .01);
    const auto before = f.alignment();
    const manif::SE3d invalid(Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()),
      Eigen::Quaterniond::Identity());
    assert(!f.updateInsBias(invalid, I, Matrix6d::Identity()*.01).accepted);
    assert(f.insBias().allFinite());
    assert(f.updateInsBias(ins, I, Matrix6d::Identity()*.01).accepted);
    assert((before.inverse()*f.alignment()).log().coeffs().norm() < 1e-12);
    for (int k = 0; k < 200; ++k) {
      f.predict(.1, I);
      if (k < 60 || k > 120) {assert(f.updateInsBias(ins, I, Matrix6d::Identity()*.01).accepted);}
      assert(f.updatePosition(Eigen::Vector3d::Zero(), I, Eigen::Matrix3d::Identity()*.01).accepted);
      assert(f.augmentedCovariance().selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() > -1e-12);
    }
    assert(f.alignment().translation().norm() < 1e-9);
    assert((f.insBias()-bias).norm() < 1e-9);
  }

  // Soft weighting admits finite outliers with bounded influence while
  // keeping the physical heading flip rejection. Covariance stays positive.
  {
    Se3Filter f;
    f.setRobustK(1);
    f.setMaxHeadingResidual(.5);
    const auto I = manif::SE3d::Identity();
    f.initialize(I, I, Matrix6d::Identity()*.01);
    assert(f.updatePosition(Eigen::Vector3d(100, 0, 0), I, Eigen::Matrix3d::Identity()*.01).accepted);
    assert(f.alignment().translation().norm() < .001);
    assert(!f.updateHeading(M_PI, I, .01).accepted);
    assert(f.covariance().selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() > 0);
  }

  // Iteration converges on a heading with roll/pitch coupling, and a linear
  // position update consumes the prior covariance only once.
  {
    Se3Filter f;
    f.setIekfIterations(5);
    f.setNisThresholdYaw(1e6);
    const auto I = manif::SE3d::Identity();
    f.initialize(I, I, Matrix6d::Identity());
    assert(f.updatePosition(Eigen::Vector3d(.2, 0, 0), I, Eigen::Matrix3d::Identity()).accepted);
    assert(std::abs(f.alignment().translation().x()-.1) < 1e-7);
    assert(std::abs(f.covariance()(0,0)-.5) < 1e-6);
    const manif::SE3d tilted(Eigen::Vector3d(1,2,0),
      Eigen::Quaterniond(Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitY())));
    assert(f.updateHeading(.3, tilted, 1e-4).accepted);
    const auto fwd = (f.alignment()*tilted).rotation().col(0).eval();
    assert(std::abs(std::atan2(fwd.y(), fwd.x())-.3) < .001);
    assert(f.covariance().selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() > 0);
  }

  // Persistent inconsistent fixes increase R on subsequent observations;
  // the first update is unchanged, and the next one is less aggressive.
  {
    Se3Filter adaptive, fixed;
    adaptive.setAdaptiveRAlpha(.5);
    const auto I = manif::SE3d::Identity();
    for (auto * f : {&adaptive, &fixed}) {
      f->setNisThresholdPosition(1e6);
      f->initialize(I, I, Matrix6d::Identity()*.01);
      assert(f->updatePosition(Eigen::Vector3d(2,0,0), I, Eigen::Matrix3d::Identity()*.01).accepted);
    }
    assert((adaptive.alignment().translation()-fixed.alignment().translation()).norm() < 1e-12);
    for (auto * f : {&adaptive, &fixed}) {
      assert(f->updatePosition(Eigen::Vector3d(2,0,0), I, Eigen::Matrix3d::Identity()*.01).accepted);
    }
    assert(adaptive.alignment().translation().x() < fixed.alignment().translation().x());
    assert(adaptive.covariance().selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() > 0);
  }

  // Both sensors remain useful while moving: track a changing INS datum,
  // survive each source's outage, and reject inconsistent attitude separately.
  {
    Se3Filter f;
    f.setInsBiasStd(.02);
    f.setRobustK(2);
    f.setIekfIterations(2);
    f.setProcessNoise(Matrix6d::Identity()*1e-5);
    const auto I = manif::SE3d::Identity();
    f.initialize(I, I, Matrix6d::Identity()*.001);
    Eigen::Vector3d b;
    int used = 0;
    for (int k = 1; k <= 300; ++k) {
      const double t = k*.1;
      const auto L = truth(t*.03);
      b = Eigen::Vector3d(.8+.04*std::sin(t*.1), -.5, .3);
      f.predict(.1, L);
      if (t < 5 || t > 10) {
        const manif::SE3d z(L.translation()+b,
          Eigen::Quaterniond(Eigen::AngleAxisd(.1, Eigen::Vector3d::UnitX())) * L.quat());
        if (f.updateInsBias(z, L, Matrix6d::Identity()*.001).accepted) {++used;}
      }
      if (t < 12 || t > 16) {
        assert(f.updatePosition(L.translation(), L, Eigen::Matrix3d::Identity()*.0025).accepted);
      }
      assert((f.vehiclePose(L).translation()-L.translation()).norm() < .1);
      assert(f.augmentedCovariance().selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() > -1e-10);
    }
    assert(used > 240);
    assert((f.insBias()-b).norm() < .04);
    // Disabling the option discards only the nuisance state, not the pose.
    const auto before = f.alignment();
    f.setInsBiasStd(0);
    assert(!f.insBiasEnabled());
    assert((before.inverse()*f.alignment()).log().coeffs().norm() < 1e-12);
  }

  // Incompatible INS attitude must not contaminate the alignment, while
  // its usable translation still feeds the bias state (failed split-yaw trial).
  {
    Se3Filter f;
    f.setInsBiasStd(.02);
    f.setRobustK(2);
    const auto I = manif::SE3d::Identity();
    f.initialize(I, I, Matrix6d::Identity()*.0001);
    const Eigen::Quaterniond q = Eigen::AngleAxisd(.04, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitX());
    const manif::SE3d z(Eigen::Vector3d(.6,0,0), q);
    for (int k = 0; k < 100; ++k) {
      f.predict(.1, I);
      assert(f.updateInsBias(z, I, Matrix6d::Identity()*1e-5).accepted);
    }
    assert(f.alignment().log().coeffs().norm() < 1e-9);
    assert((f.insBias()-z.translation()).norm() < 1e-9);
  }

  std::printf(
    "test_se3_filter: OK (vehicle err %.3e m, outlier NIS %.1f, "
    "residual with E ignored %.2f)\n",
    err.norm(), bad.nis, no_extrinsic.residual.norm());
  std::printf(
    "  heading-aided: %ld/400 accepted, yaw error %.4f -> %.4f rad "
    "(position-only reached %.4f)\n",
    yaw_accepted, yaw_err0, yaw_err_aided, yaw_err1);
  std::printf(
    "  position-only: %ld/400 accepted, yaw error %.4f -> %.4f rad, "
    "final position error %.3f m\n",
    pos_accepted, yaw_err0, yaw_err1, pos_err.norm());
  return 0;
}
