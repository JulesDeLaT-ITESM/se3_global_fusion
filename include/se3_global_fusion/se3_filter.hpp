// SE(3) global alignment EKF, v0.1.
//
// State:       X = T_map_odom in SE(3) -- the alignment between the global
//              (Ellipse-D) frame and Leg-KILO's local odometry frame.
// Error state: left perturbation about a pivot c at the vehicle,
//                X_true = Tr(c) * Exp(dxi) * Tr(-c) * X,
//              dxi in R^6 ordered [rho_x rho_y rho_z theta_x theta_y theta_z]
//              (manif order), map axes. c follows the vehicle: predict() moves
//              it and transports P exactly (see setPivot).
//
// Why not about the map origin: there, a rotation error is a rotation about a
// point the vehicle may be 29 km from, so theta and position couple through a
// 29 km lever arm. 1 mrad of yaw noise in Q became 29 m of position noise, and
// position fixes were explained by rotating the whole map. About the vehicle,
// Q means what LIO drift physically is -- rotation and translation noise AT the
// vehicle -- and yaw still becomes observable the honest way: transporting P
// over a drive of length d turns yaw uncertainty into d x theta of position.
//
// Why the alignment and not the vehicle pose directly: composing a LIO body
// increment onto an SBG body pose diverges as the vehicle turns, because the
// two estimators do not share a body frame (the Ellipse-D reports imu_link,
// Leg-KILO reports the Ouster IMU frame).
//
// That body extrinsic E = T_liobody_sbgbody has to be modelled, not absorbed:
// the sensors are related by Z = X * L * E, and no constant X satisfies
// Z = X * L when E has a rotation. E is a fixed input here (identity until
// calibrated); scripts/estimate_extrinsic.py recovers it from a bag by solving
// the hand-eye problem on the two attitude streams.
//
// Prediction is a random walk: the alignment only moves as Leg-KILO drifts, so
// X is held and P grows by Q_t*dt + Q_d*ds (distance noise defaults to zero).
//
// Measurement: Z = T_map_base from the Ellipse-D, predicted as h(X) = X * L
// with L = T_odom_base from Leg-KILO. With the pivoted left perturbation the
// residual r = Log(Tr(-c) * Z * (X*L)^-1 * Tr(c)) equals the error dxi exactly
// when Z is consistent, so H = I_6 and the update keeps the plain form below.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>

#include <Eigen/Dense>
#include <manif/SE3.h>

namespace se3_global_fusion
{

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

struct UpdateResult
{
  bool accepted{false};
  double nis{0.0};
  Vector6d residual{Vector6d::Zero()};
};

class Se3Filter
{
public:
  // Validate without repairing inputs: accepted covariances keep their exact
  // coefficients and the nominal update keeps its floating-point operation order.
  static bool validPose(const manif::SE3d & pose)
  {
    return pose.coeffs().allFinite() && std::abs(pose.quat().squaredNorm() - 1.0) <= 1e-6;
  }
  static bool validCovariance(const Eigen::MatrixXd & R)
  {
    if (R.rows() == 0 || R.rows() != R.cols() || !R.allFinite() ||
        (R.diagonal().array() < 0.0).any()) {return false;}
    const double scale = R.cwiseAbs().maxCoeff();
    if (scale == 0.0) {return true;}
    const Eigen::MatrixXd normalized = R / scale;
    constexpr double tolerance = 64 * std::numeric_limits<double>::epsilon();
    if ((normalized - normalized.transpose()).cwiseAbs().maxCoeff() > tolerance) {return false;}
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(normalized, Eigen::EigenvaluesOnly);
    return eig.info() == Eigen::Success && eig.eigenvalues().allFinite() &&
      eig.eigenvalues().minCoeff() >= -tolerance;
  }

  // Continuous-time process noise density in the map tangent space (variances
  // per second); scaled by dt on every prediction.
  void setProcessNoise(const Matrix6d & q_density) {
    if (validCovariance(q_density)) {q_density_ = q_density;}
  }
  // Variances per metre of LIO path, in map axes at the vehicle pivot.
  // Keep Q_t for time-dependent drift, or set it to zero for pure distance noise.
  void setDistanceProcessNoise(const Matrix6d & q_density) {
    if (validCovariance(q_density)) {q_distance_ = q_density;}
  }
  void setNisThreshold(double t) { nis_threshold_ = t; }
  // E = T_liobody_sbgbody, the fixed transform from Leg-KILO's body frame to
  // the frame the Ellipse-D reports its pose in.
  void setExtrinsic(const manif::SE3d & e) {if (validPose(e)) {extrinsic_ = e;}}

  // INS position is h(X)+b in map axes; GNSS fixes anchor h(X).
  // Zero preserves the six-state path, including floating-point operation order.
  void setAdaptiveRAlpha(double a) {adaptive_r_alpha_ = std::clamp(a, 0.0, 1.0);}
  void setIekfIterations(int n) {iekf_iterations_ = std::clamp(n, 1, 10);}
  void setRobustK(double k) {robust_k_ = std::max(0.0, k);}
  void setInsBiasStd(double sd)
  {
    ins_bias_std_ = std::max(0.0, sd);
    if (ins_bias_std_ == 0.0) {
      bias_initialized_ = false;
      ins_bias_.setZero(); bias_cross_.setZero(); bias_cov_.setZero();
    }
  }
  bool insBiasEnabled() const {return ins_bias_std_ > 0.0;}
  const Eigen::Vector3d & insBias() const {return ins_bias_;}
  Eigen::MatrixXd augmentedCovariance() const
  {
    Eigen::MatrixXd P = Eigen::MatrixXd::Zero(9, 9);
    P.topLeftCorner(6, 6) = P_;
    P.topRightCorner(6, 3) = bias_cross_;
    P.bottomLeftCorner(3, 6) = bias_cross_.transpose();
    P.bottomRightCorner(3, 3) = bias_cov_;
    return P;
  }

  UpdateResult updateInsBias(const manif::SE3d & z, const manif::SE3d & L, const Matrix6d & R)
  {
    if (!initialized_ || !validPose(z) || !validPose(L) || !validCovariance(R)) {return {};}
    const auto predicted = predict_pose(L);
    if (!bias_initialized_) {
      // Conditional initialization: an unknown source datum contains no new
      // position information. Preserve pose and its uncertainty at first contact.
      ins_bias_ = z.translation() - predicted.translation();
      bias_cross_ = -P_.leftCols<3>();
      bias_cov_ = P_.topLeftCorner<3, 3>() + R.topLeftCorner<3, 3>();
      bias_initialized_ = true;
      UpdateResult out;
      out.accepted = true;
      return out;
    }
    // Independent gates prevent an attitude/extrinsic discrepancy from
    // starving the translation-bias estimator (or vice versa).
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, 9);
    H.leftCols(3).setIdentity();
    H.middleCols(3, 3) = -skew(predicted.translation() - pivot_);
    H.rightCols(3).setIdentity();
    const auto out = jointUpdate(z.translation() - predicted.translation() - ins_bias_,
      H, R.topLeftCorner<3, 3>(), nis_threshold_pos_);
    const manif::SE3d rotation_only(Eigen::Vector3d::Zero(),
      z.quat() * predict_pose(L).quat().conjugate());
    const Eigen::Vector3d angle = rotation_only.log().coeffs().tail<3>();
    if (std::abs(angle.z()) <= max_heading_residual_) {
      H.setZero();
      H.middleCols(3, 3).setIdentity();
      jointUpdate(angle, H, R.bottomRightCorner<3, 3>(), nis_threshold_pos_, false);
    }
    return out;
  }

  // Seed the alignment from one synchronised pair so the predicted vehicle pose
  // matches the measurement exactly at t0.
  void initialize(const manif::SE3d & z_map_base, const manif::SE3d & T_odom_base,
    const Matrix6d & P0)
  {
    if (!validPose(z_map_base) || !validPose(T_odom_base) || !validCovariance(P0)) {return;}
    const auto candidate = z_map_base * (T_odom_base * extrinsic_).inverse();
    if (!validPose(candidate) || !(candidate * T_odom_base * extrinsic_).coeffs().allFinite()) {return;}
    T_map_odom_ = candidate;
    seeded(T_odom_base, P0);
  }

  bool initialized() const { return initialized_; }
  const manif::SE3d & alignment() const { return T_map_odom_; }
  const Matrix6d & covariance() const { return P_; }

  manif::SE3d vehiclePose(const manif::SE3d & T_odom_base) const
  {
    return publishedAlignment() * T_odom_base;
  }

  // The alignment the consumer sees. Direct by default; output blending or
  // the legacy slew mode can delay corrections without feeding back into P.
  const manif::SE3d & publishedAlignment() const
  {
    if (output_blend_s_ > 0.0) {return T_blend_;}
    return slew_t_ > 0.0 ? T_out_ : T_map_odom_;
  }

  // Bound on how fast the PUBLISHED alignment tracks the filter's, in metres
  // and radians per second. 0 publishes the filter's estimate directly.
  //
  // The filter itself is left alone. Clamping the Kalman step instead was tried
  // and is much worse than doing nothing: the corrections this filter needs are
  // large, starving them made it diverge to 30 km. The estimate is allowed to
  // jump; what a vehicle cannot accept is the OUTPUT jumping, and map->odom is
  // a drift correction, so nothing is lost by letting it catch up over a second
  // instead of instantly.
  void setOutputSlewRate(double m_per_s, double rad_per_s)
  {
    slew_t_ = m_per_s;
    slew_r_ = rad_per_s;
  }

  // Spread the net estimator correction seen at each LIO tick over this many
  // seconds. A quintic transition has zero endpoint velocity/acceleration;
  // overlapping corrections compose in arrival order and finish exactly.
  // This changes only the published alignment, never the estimate or P.
  // Zero retains direct output (or the legacy slew mode, if configured).
  void setOutputBlendDuration(double seconds)
  {
    output_blend_s_ = std::isfinite(seconds) && seconds > 0.0 ? seconds : 0.0;
    output_steps_.clear();
    T_blend_ = T_blend_base_ = T_blend_target_ = T_map_odom_;
    last_output_t_ = -std::numeric_limits<double>::infinity();
  }

  // Called once per accepted LIO sample, after processing covered measurements.
  // Measurement predict(dt) can span an entire outage, so it must NOT drive
  // output smoothing: the first returning fix would spend 60 s of slew at once.
  void advanceOutput(double t, const manif::SE3d & L)
  {
    if (output_blend_s_ <= 0.0 || !initialized_ || !std::isfinite(t) || !validPose(L)) {return;}
    if (t <= last_output_t_) {return;}
    last_output_t_ = t;
    // An unchanged estimate must not create roundoff-sized corrections on
    // every output tick during an outage; completed blends then settle exactly.
    if ((T_map_odom_.coeffs() - T_blend_target_.coeffs()).squaredNorm() > 0.0) {
      const Eigen::Vector3d c = (T_blend_target_ * L).translation();
      const Vector6d delta = (shift(-c) * T_map_odom_ *
        T_blend_target_.inverse() * shift(c)).log().coeffs();
      output_steps_.push_back({t, c, delta});
      T_blend_target_ = T_map_odom_;
    }
    auto step = [&](const OutputStep & s, double fraction) {
        return shift(s.pivot) * manif::SE3Tangentd(Vector6d(s.delta * fraction)).exp() *
               shift(-s.pivot);
      };
    while (!output_steps_.empty() && t - output_steps_.front().t >= output_blend_s_) {
      T_blend_base_ = step(output_steps_.front(), 1.0) * T_blend_base_;
      output_steps_.pop_front();
    }
    if (output_steps_.empty()) {
      // Avoid accumulated roundoff once all corrections have finished.
      T_blend_base_ = T_blend_target_;
    }
    T_blend_ = T_blend_base_;
    for (const auto & s : output_steps_) {
      const double u = std::clamp((t - s.t) / output_blend_s_, 0.0, 1.0);
      const double w = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
      T_blend_ = step(s, w) * T_blend_;
    }
  }

  // Rewind changes the estimator, never poses already published to consumers.
  void restoreOutputFrom(const Se3Filter & live)
  {
    T_out_ = live.T_out_;
    T_blend_ = live.T_blend_;
    T_blend_base_ = live.T_blend_base_;
    T_blend_target_ = live.T_blend_target_;
    last_output_t_ = live.last_output_t_;
    output_steps_ = live.output_steps_;
  }

  // X unchanged; the pivot moves to the vehicle, then P += Q_t*dt + Q_d*ds.
  // ds is accumulated LIO path length, supplied once by the timestamp-aware
  // caller; it must not include alignment corrections or duplicate late data.
  void predict(double dt, const manif::SE3d & T_odom_base, double ds = 0.0)
  {
    if (!std::isfinite(dt) || !std::isfinite(ds) || !validPose(T_odom_base)) {return;}
    const Eigen::Vector3d next_pivot = predict_pose(T_odom_base).translation();
    if (!next_pivot.allFinite()) {return;}
    setPivot(next_pivot);
    P_ += q_density_ * (dt > 0.0 ? dt : 0.0);
    if (ds > 0.0) {P_ += q_distance_ * ds;}
    if (bias_initialized_) {bias_cov_.diagonal().array() += ins_bias_std_*ins_bias_std_*std::max(0.0, dt);}
    symmetrize();
    slewOutput(dt);
  }

  // Left-invariant residual, chi-squared gate, Joseph-form covariance update.
  UpdateResult update(
    const manif::SE3d & z_map_base, const manif::SE3d & T_odom_base, const Matrix6d & R)
  {
    UpdateResult out;
    if (!initialized_ || !validPose(z_map_base) || !validPose(T_odom_base) ||
        !validCovariance(R)) {return out;}
    const manif::SE3d predicted = predict_pose(T_odom_base);
    out.residual = (shift(-pivot_) * z_map_base * predicted.inverse() * shift(pivot_))
      .log().coeffs();

    if (bias_initialized_) {
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(6, 9);
      H.leftCols(6).setIdentity();
      return jointUpdate(out.residual, H, R, nis_threshold_);
    }
    Matrix6d effective_R = R;
    const Matrix6d S = P_ + R;
    if (!S.allFinite()) {return out;}
    Eigen::LDLT<Matrix6d> ldlt(S);
    if (!validInnovation(ldlt)) {return out;}
    out.nis = out.residual.dot(ldlt.solve(out.residual));
    if ((robust_k_ > 0.0 || adaptive_r_alpha_ > 0.0) && std::isfinite(out.nis) && out.nis >= 0.0) {
      effective_R *= noiseScale(out.nis, 6, 2);
      if (!effective_R.allFinite()) {return out;}
      ldlt.compute(P_ + effective_R);
      if (!validInnovation(ldlt)) {return out;}
    }
    if (!std::isfinite(out.nis) || out.nis < 0.0 || (robust_k_ <= 0.0 && !(out.nis < nis_threshold_))) {  // also rejects NaN
      return out;
    }

    const Matrix6d I = Matrix6d::Identity();
    const Matrix6d K = P_ * ldlt.solve(I);
    const Vector6d step = clampStep(K * out.residual);
    const Matrix6d IKH = I - K;
    P_ = IKH * P_ * IKH.transpose() + K * effective_R * K.transpose();
    symmetrize();
    correct(step);

    out.accepted = true;
    return out;
  }

  // Position-only update, for the stretch of a run where the Ellipse-D has a
  // GNSS fix but no full INS solution, so there is no attitude to compare
  // against -- only /sbg/ekf_nav.
  //
  // Same pivoted perturbation. The predicted position under a perturbation is
  //   p(dxi) ~ t + rho - [t - c]x * theta,
  // so H = [I3  -[t - c]x], and t - c is ~0 because predict() pivots on this
  // very point. Yaw is not observable from one fix; it becomes observable as
  // the vehicle drives, through the cross-covariance the pivot transport builds.
  UpdateResult updatePosition(
    const Eigen::Vector3d & z_position, const manif::SE3d & T_odom_base,
    const Eigen::Matrix3d & R)
  {
    if (!initialized_ || !z_position.allFinite() || !validPose(T_odom_base) ||
        !validCovariance(R)) {return {};}
    if (iekf_iterations_ > 1) {return iteratedUpdate(z_position, T_odom_base, R, false);}
    UpdateResult out;
    const Eigen::Vector3d t = predict_pose(T_odom_base).translation();
    const Eigen::Vector3d r = z_position - t;
    out.residual.head<3>() = r;

    Eigen::Matrix<double, 3, 6> H;
    H << Eigen::Matrix3d::Identity(), -skew(t - pivot_);

    if (bias_initialized_) {
      Eigen::MatrixXd Hj = Eigen::MatrixXd::Zero(3, 9);
      Hj.leftCols(6) = H;
      return jointUpdate(r, Hj, R, nis_threshold_pos_);
    }
    Eigen::Matrix3d effective_R = R;
    const Eigen::Matrix3d S = H * P_ * H.transpose() + R;
    if (!S.allFinite()) {return out;}
    Eigen::LDLT<Eigen::Matrix3d> ldlt(S);
    if (!validInnovation(ldlt)) {return out;}
    out.nis = r.dot(ldlt.solve(r));
    if ((robust_k_ > 0.0 || adaptive_r_alpha_ > 0.0) && std::isfinite(out.nis) && out.nis >= 0.0) {
      effective_R *= noiseScale(out.nis, 3, 0);
      if (!effective_R.allFinite()) {return out;}
      ldlt.compute(H * P_ * H.transpose() + effective_R);
      if (!validInnovation(ldlt)) {return out;}
    }
    if (!std::isfinite(out.nis) || out.nis < 0.0 || (robust_k_ <= 0.0 && !(out.nis < nis_threshold_pos_))) {  // also rejects NaN
      return out;
    }

    const Eigen::Matrix<double, 6, 3> K = P_ * H.transpose() * ldlt.solve(Eigen::Matrix3d::Identity());
    const Vector6d step = clampStep(K * r);
    const Matrix6d IKH = Matrix6d::Identity() - K * H;
    P_ = IKH * P_ * IKH.transpose() + K * effective_R * K.transpose();
    symmetrize();
    correct(step);

    out.accepted = true;
    return out;
  }

  // Heading update, 1 degree of freedom.
  //
  // Position fixes leave yaw nearly unobservable: it only enters the position
  // residual through the [t]x block, so it drifts. Measured on the Porsche bag,
  // position-only fusion holds 1.6 m of position while its yaw wanders 12.7 deg
  // (1 sigma) against GNSS course -- a track that is right and a pose that is
  // not, which shows up the moment scans are placed with it.
  //
  // z_yaw is the heading of the vehicle body in the map frame, ENU convention
  // (radians counter-clockwise from east). On a dual-antenna unit that is
  // /sbg/gps_hdt; on a single-antenna one it is course over ground, valid only
  // while moving, so the caller gates on speed.
  //
  // Under the left perturbation the predicted yaw moves with theta_z to first
  // order, so H = [0 0 0 0 0 1]. That ignores the roll/pitch coupling, which is
  // a few percent for a car and not worth the extra terms here.
  UpdateResult updateHeading(
    double z_yaw, const manif::SE3d & T_odom_base, double yaw_variance)
  {
    if (!initialized_ || !std::isfinite(z_yaw) || !validPose(T_odom_base) ||
        !std::isfinite(yaw_variance) || yaw_variance < 0.0) {return {};}
    if (iekf_iterations_ > 1) {
      return iteratedUpdate(Eigen::VectorXd::Constant(1, z_yaw), T_odom_base,
        Eigen::MatrixXd::Constant(1, 1, yaw_variance), true);
    }
    UpdateResult out;
    const Eigen::Vector3d fwd = predict_pose(T_odom_base).rotation() * Eigen::Vector3d::UnitX();
    const double yaw_pred = std::atan2(fwd.y(), fwd.x());

    double r = z_yaw - yaw_pred;
    // Preserve the usual one-turn arithmetic exactly; bound work for arbitrary
    // finite angles where repeated subtraction may not even make progress.
    if (std::abs(r) > 4.0 * M_PI) {r = std::remainder(r, 2.0 * M_PI);}
    while (r > M_PI) {r -= 2.0 * M_PI;}
    while (r < -M_PI) {r += 2.0 * M_PI;}
    out.residual(5) = r;

    // A hard limit before the statistical gate. Course over ground is not
    // heading when the vehicle crawls or reverses -- it flips by pi -- and a
    // chi-squared gate loose enough to admit an honest heading is also loose
    // enough to admit that flip, which yanks the whole map round in one step.
    // On the Porsche bag those flips are the 0.2 s, 400 m spikes. A car cannot
    // really be this far from a working prior, so it is rejected on physics
    // rather than on statistics.
    if (std::abs(r) > max_heading_residual_) {
      return out;
    }

    if (bias_initialized_) {
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 9);
      H(0, 5) = 1.0;
      const Eigen::VectorXd residual = Eigen::VectorXd::Constant(1, r);
      return jointUpdate(residual, H, Eigen::MatrixXd::Constant(1, 1, yaw_variance), nis_threshold_yaw_);
    }
    double S = P_(5, 5) + yaw_variance;
    if (!std::isfinite(S) || !(S > 0.0)) {return out;}
    out.nis = r * r / S;
    if ((robust_k_ > 0.0 || adaptive_r_alpha_ > 0.0) && std::isfinite(out.nis) && out.nis >= 0.0) {
      yaw_variance *= noiseScale(out.nis, 1, 1);
      S = P_(5, 5) + yaw_variance;
      if (!std::isfinite(S) || !(S > 0.0)) {return out;}
    }
    if (!std::isfinite(out.nis) || out.nis < 0.0 || (robust_k_ <= 0.0 && !(out.nis < nis_threshold_yaw_))) {  // also rejects NaN
      return out;
    }

    const Vector6d K = P_.col(5) / S;
    const Vector6d step = clampStep(K * r);

    Matrix6d IKH = Matrix6d::Identity();
    IKH.col(5) -= K;
    P_ = IKH * P_ * IKH.transpose() + K * yaw_variance * K.transpose();
    symmetrize();
    correct(step);

    out.accepted = true;
    return out;
  }

  void setNisThresholdYaw(double t) { nis_threshold_yaw_ = t; }

  // Recover from a shut gate without moving the state.
  //
  // Re-anchoring works -- it is what keeps this filter from locking out -- but
  // it is a hard reset, and the published pose teleports every time. Measured
  // on the Porsche bag, 143 re-anchors over 39 minutes put the fused track at
  // 421 m/s^2 of implied acceleration at the 99th percentile, against 3.2 for
  // Leg-KILO alone. The position error stayed near a metre throughout, so no
  // error metric against the fixes shows this; the scans placed with those
  // poses do, and a vehicle would feel it.
  //
  // Inflating P instead says "the state is less certain than I claimed"
  // without asserting anything new about where the vehicle is. The gate
  // reopens, the next updates pull the state in over several steps, and the
  // trajectory stays continuous.
  void inflateCovariance(double factor)
  {
    if (factor > 1.0) {
      P_ *= factor;
      symmetrize();
    }
  }

  // Cap on how far one update may move the alignment: metres of translation and
  // radians of rotation.
  //
  // The published pose is X * L, so every correction to X lands on the output
  // whole and immediately. An unclamped filter is free to move X by the entire
  // residual in one step, and on this data it does -- the fused track reaches
  // implied accelerations in the thousands of m/s^2 while its error against the
  // fixes stays near a metre. A vehicle cannot be told to jump three metres
  // sideways between two poses, whichever of the two is closer to the truth.
  //
  // Clamping makes the estimate suboptimal in the Kalman sense and slows
  // convergence after a real fault. That is the accepted trade in a localiser
  // that feeds control: map->odom is corrected gradually so odom->base stays
  // continuous. 0 disables it.
  void setMaxCorrection(double translation_m, double rotation_rad)
  {
    max_correction_t_ = translation_m;
    max_correction_r_ = rotation_rad;
  }
  void setMaxHeadingResidual(double rad) { max_heading_residual_ = rad; }

  // Seed or re-anchor from a position fix alone: shift the alignment so the
  // predicted position lands on the fix, and keep the alignment rotation.
  //
  // Keeping the rotation matters on a re-anchor. Yaw is only observable through
  // motion, so it is the expensive part of what the filter has learned; resetting
  // it to identity throws that away and the next fixes are gated for the same
  // reason, which turns one re-anchor into a cascade.
  void initializePosition(
    const Eigen::Vector3d & z_position, const manif::SE3d & T_odom_base, const Matrix6d & P0)
  {
    if (!z_position.allFinite() || !validPose(T_odom_base) || !validCovariance(P0)) {return;}
    const Eigen::Quaterniond r = T_map_odom_.quat();
    const Eigen::Vector3d body = (T_odom_base * extrinsic_).translation();
    const manif::SE3d candidate(z_position - r * body, r);
    if (!validPose(candidate) || !(candidate * T_odom_base * extrinsic_).coeffs().allFinite()) {return;}
    T_map_odom_ = candidate;
    seeded(T_odom_base, P0);
  }

  void setNisThresholdPosition(double t) { nis_threshold_pos_ = t; }

  // Seed position AND yaw from the first fix that has both.
  //
  // Seeding position alone leaves the alignment rotation at identity, but the
  // LIO frame's yaw has nothing to do with north: on the Porsche bag that is a
  // 118 deg initial heading error. Every subsequent measurement then sits far
  // outside its gate, so the filter can never learn the yaw that would let it
  // accept the measurements -- it either locks out or has to be re-anchored
  // continuously, which is what made the published pose jump. Starting from a
  // heading removes the whole problem.
  //
  // Map and odom are both gravity-aligned, so the alignment is a yaw and a
  // translation; roll and pitch stay with the LIO.
  void initializePositionHeading(
    const Eigen::Vector3d & z_position, double z_yaw, const manif::SE3d & T_odom_base,
    const Matrix6d & P0)
  {
    if (!z_position.allFinite() || !std::isfinite(z_yaw) ||
        !validPose(T_odom_base) || !validCovariance(P0)) {return;}
    const manif::SE3d body = T_odom_base * extrinsic_;
    const Eigen::Vector3d f = body.rotation() * Eigen::Vector3d::UnitX();
    const double dyaw = z_yaw - std::atan2(f.y(), f.x());
    const Eigen::Quaterniond r(Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()));
    const manif::SE3d candidate(z_position - r * body.translation(), r);
    if (!validPose(candidate) || !(candidate * T_odom_base * extrinsic_).coeffs().allFinite()) {return;}
    T_map_odom_ = candidate;
    seeded(T_odom_base, P0);
  }

  const Eigen::Vector3d & pivot() const { return pivot_; }

  // Move the pivot to c, re-expressing the error there. From
  //   Tr(c1) Exp(xi1) Tr(-c1) = Tr(c2) Exp(xi2) Tr(-c2)
  // xi2 = Ad(Tr(c1 - c2)) xi1: rotation unchanged, rho2 = rho1 + (c1 - c2) x theta.
  // Linear and exact, so P transports as A P A^T with nothing lost.
  void setPivot(const Eigen::Vector3d & c)
  {
    if (!c.allFinite()) {return;}
    Matrix6d A = Matrix6d::Identity();
    A.topRightCorner<3, 3>() = skew(pivot_ - c);
    P_ = A * P_ * A.transpose();
    if (bias_initialized_) {bias_cross_ = A * bias_cross_;}
    symmetrize();
    pivot_ = c;
  }

private:
  template<class Matrix>
  static bool validInnovation(const Eigen::LDLT<Matrix> & ldlt)
  {
    return ldlt.info() == Eigen::Success && ldlt.vectorD().allFinite() &&
      (ldlt.vectorD().array() > 0.0).all();
  }

  // Re-linearize in coordinates of the fixed prior, without counting the
  // measurement repeatedly. Numerical derivatives include yaw/lever-arm
  // coupling and the SE(3) exponential; this path is intentionally optional.
  UpdateResult iteratedUpdate(const Eigen::VectorXd & z, const manif::SE3d & L,
    const Eigen::MatrixXd & R, bool heading)
  {
    const int n = bias_initialized_ ? 9 : 6;
    const int m = z.size();
    const Eigen::MatrixXd prior = bias_initialized_ ? augmentedCovariance() : Eigen::MatrixXd(P_);
    Eigen::VectorXd delta = Eigen::VectorXd::Zero(n);
    auto observe = [&](const Eigen::VectorXd & d) -> Eigen::VectorXd {
        const auto X = shift(pivot_) * manif::SE3Tangentd(Vector6d(d.head<6>())).exp() *
          shift(-pivot_) * T_map_odom_;
        const auto pose = X * L * extrinsic_;
        if (!heading) {return pose.translation();}
        const auto fwd = pose.rotation().col(0).eval();
        return Eigen::VectorXd::Constant(1, std::atan2(fwd.y(), fwd.x()));
      };
    auto difference = [&](Eigen::VectorXd a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
        a -= b;
        if (heading) {a(0) = std::remainder(a(0), 2*M_PI);}
        return a;
      };
    auto jacobian = [&](const Eigen::VectorXd & d) -> Eigen::MatrixXd {
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, n);
        for (int j = 0; j < 6; ++j) {
          const double eps = j < 3 ? 1e-4 : 1e-6;
          Eigen::VectorXd plus = d, minus = d;
          plus(j) += eps; minus(j) -= eps;
          H.col(j) = difference(observe(plus), observe(minus))/(2*eps);
        }
        return H;
      };
    UpdateResult out;
    Eigen::VectorXd residual = difference(z, observe(delta));
    if (heading) {
      out.residual(5) = residual(0);
      if (std::abs(residual(0)) > max_heading_residual_) {return out;}
    } else {out.residual.head<3>() = residual;}
    Eigen::MatrixXd H = jacobian(delta);
    Eigen::MatrixXd S = H * prior * H.transpose() + R;
    if (!S.allFinite()) {return out;}
    Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
    if (!validInnovation(ldlt)) {return out;}
    out.nis = residual.dot(ldlt.solve(residual));
    const double gate = heading ? nis_threshold_yaw_ : nis_threshold_pos_;
    if (!std::isfinite(out.nis) || out.nis < 0.0 || (robust_k_ <= 0 && !(out.nis < gate))) {return out;}
    const Eigen::MatrixXd effective_R = R * noiseScale(out.nis, m, heading ? 1 : 0);
    Eigen::MatrixXd K;
    for (int j = 0; j < iekf_iterations_; ++j) {
      H = jacobian(delta);
      residual = difference(z, observe(delta));
      S = H * prior * H.transpose() + effective_R;
      if (!S.allFinite()) {return out;}
      ldlt.compute(S);
      if (!validInnovation(ldlt)) {return out;}
      K = prior * H.transpose() * ldlt.solve(Eigen::MatrixXd::Identity(m, m));
      const Eigen::VectorXd next = K * (residual + H * delta);
      const double change = (next-delta).norm();
      delta = next;
      if (change < 1e-7) {break;}
    }
    const Vector6d step = clampStep(delta.head<6>());
    const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n) - K*H;
    Eigen::MatrixXd next = A*prior*A.transpose() + K*effective_R*K.transpose();
    next = (0.5*(next+next.transpose())).eval();
    P_ = next.topLeftCorner(6,6);
    if (bias_initialized_) {
      ins_bias_ += delta.tail<3>();
      bias_cross_ = next.topRightCorner(6,3);
      bias_cov_ = next.bottomRightCorner(3,3);
    }
    correct(step);
    out.accepted = true;
    return out;
  }

  // Per-observation EWMA; the past scale is used now, the current innovation
  // changes only the next update. Never reduce stated sensor covariance.
  double noiseScale(double nis, int dimension, int slot, bool robust = true)
  {
    double scale = 1.0;
    if (adaptive_r_alpha_ > 0.0 && std::isfinite(nis)) {
      scale = adaptive_r_scale_[slot];
      const double target = std::clamp(nis/dimension, 1.0, 25.0);
      adaptive_r_scale_[slot] += adaptive_r_alpha_*(target-adaptive_r_scale_[slot]);
    }
    return scale * (robust ? robustScale(nis) : 1.0);
  }

  double robustScale(double nis) const
  {
    return robust_k_ > 0.0 ? std::max(1.0, nis/(robust_k_*robust_k_)) : 1.0;
  }
  UpdateResult jointUpdate(const Eigen::VectorXd & r, const Eigen::MatrixXd & H,
    const Eigen::MatrixXd & R, double gate, bool soft_gate = true)
  {
    UpdateResult out;
    if (r.size() == 1) {out.residual(5) = r(0);}
    else {out.residual.head(r.size()) = r;}
    const Eigen::MatrixXd P = augmentedCovariance();
    const Eigen::MatrixXd S = H * P * H.transpose() + R;
    if (!S.allFinite()) {return out;}
    Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
    if (!validInnovation(ldlt)) {return out;}
    Eigen::MatrixXd effective_R = R;
    out.nis = r.dot(ldlt.solve(r));
    if (((soft_gate && robust_k_ > 0.0) || adaptive_r_alpha_ > 0.0) && std::isfinite(out.nis) && out.nis >= 0.0) {
      const int slot = r.size() == 6 ? 2 : (r.size() == 1 ? 1 : (H.rightCols(3).norm() > 0 ? 3 :
        (H.leftCols(3).norm() > 0 ? 0 : 4)));
      effective_R *= noiseScale(out.nis, r.size(), slot, soft_gate);
      if (!effective_R.allFinite()) {return out;}
      ldlt.compute(H * P * H.transpose() + effective_R);
      if (!validInnovation(ldlt)) {return out;}
    }
    if (!std::isfinite(out.nis) || out.nis < 0.0 || ((!soft_gate || robust_k_ <= 0.0) && !(out.nis < gate))) {return out;}
    const Eigen::MatrixXd K = P * H.transpose() * ldlt.solve(Eigen::MatrixXd::Identity(r.size(), r.size()));
    const Eigen::VectorXd delta = K * r;
    const Vector6d step = clampStep(delta.head<6>());
    ins_bias_ += delta.tail<3>();
    const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(9, 9) - K * H;
    Eigen::MatrixXd next = A * P * A.transpose() + K * effective_R * K.transpose();
    next = (0.5 * (next + next.transpose())).eval();
    P_ = next.topLeftCorner(6, 6);
    bias_cross_ = next.topRightCorner(6, 3);
    bias_cov_ = next.bottomRightCorner(3, 3);
    correct(step);
    out.accepted = true;
    return out;
  }

  manif::SE3d predict_pose(const manif::SE3d & T_odom_base) const
  {
    return T_map_odom_ * T_odom_base * extrinsic_;
  }

  static manif::SE3d shift(const Eigen::Vector3d & c)
  {
    return manif::SE3d(c, Eigen::Quaterniond::Identity());
  }

  // Inject after the Joseph update, then express its covariance at the new
  // nominal pose. For the pivoted LEFT error, the reset map is
  //   e_new = Log(Exp(dxi + e) Exp(-dxi)), D_e e_new|0 = J_l(dxi).
  // The pivot remains fixed here. The additive map-frame bias has identity
  // reset, so its cross covariance changes by J_l and its marginal is unchanged.
  void correct(const Vector6d & dxi)
  {
    T_map_odom_ = shift(pivot_) * manif::SE3Tangentd(dxi).exp() * shift(-pivot_) * T_map_odom_;
    if (dxi.isZero(0.0)) return;
    const Matrix6d J = manif::SE3Tangentd(dxi).ljac();
    P_ = J * P_ * J.transpose();
    if (bias_initialized_) bias_cross_ = J * bias_cross_;
    symmetrize();
  }

  // P0 is stated at the vehicle, so the pivot goes there with it.
  void seeded(const manif::SE3d & T_odom_base, const Matrix6d & P0)
  {
    if (!initialized_) {
      T_out_ = T_map_odom_;
      T_blend_ = T_blend_base_ = T_blend_target_ = T_map_odom_;
    }
    pivot_ = predict_pose(T_odom_base).translation();
    P_ = P0;
    // A hard pose reset invalidates the old cross covariance. Retain the
    // learned datum, but conservatively forget its correlation with this pose.
    if (bias_initialized_) {bias_cross_.setZero(); bias_cov_ += P0.topLeftCorner<3, 3>();}
    initialized_ = true;
  }
  // Scale the whole step down rather than clipping components, so a clamped
  // correction still points where the update wanted to go.
  Vector6d clampStep(const Vector6d & dxi) const
  {
    Vector6d out = dxi;
    if (max_correction_t_ > 0.0) {
      const double n = out.head<3>().norm();
      if (n > max_correction_t_) {out.head<3>() *= max_correction_t_ / n;}
    }
    if (max_correction_r_ > 0.0) {
      const double n = out.tail<3>().norm();
      if (n > max_correction_r_) {out.tail<3>() *= max_correction_r_ / n;}
    }
    return out;
  }

  static Eigen::Matrix3d skew(const Eigen::Vector3d & v)
  {
    Eigen::Matrix3d m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
  }

  // Move T_out_ toward T_map_odom_ by at most the slew rate times dt, along the
  // geodesic between them so position and rotation stay consistent. Taken
  // about the pivot, so the translation rate is what the vehicle feels.
  void slewOutput(double dt)
  {
    if (slew_t_ <= 0.0 || dt <= 0.0) {return;}
    const manif::SE3Tangentd d =
      (shift(-pivot_) * T_map_odom_ * T_out_.inverse() * shift(pivot_)).log();
    const double nt = d.coeffs().head<3>().norm();
    const double nr = d.coeffs().tail<3>().norm();
    double f = 1.0;
    if (nt > slew_t_ * dt) {f = std::min(f, slew_t_ * dt / nt);}
    if (slew_r_ > 0.0 && nr > slew_r_ * dt) {f = std::min(f, slew_r_ * dt / nr);}
    T_out_ = shift(pivot_) * manif::SE3Tangentd(Vector6d(d.coeffs() * f)).exp() *
      shift(-pivot_) * T_out_;
  }

  void symmetrize() { P_ = 0.5 * (P_ + P_.transpose()).eval(); }

  struct OutputStep
  {
    double t;
    Eigen::Vector3d pivot;
    Vector6d delta;
  };
  std::deque<OutputStep> output_steps_;
  double output_blend_s_{0.0};
  double last_output_t_{-std::numeric_limits<double>::infinity()};
  manif::SE3d T_blend_{manif::SE3d::Identity()};
  manif::SE3d T_blend_base_{manif::SE3d::Identity()};
  manif::SE3d T_blend_target_{manif::SE3d::Identity()};
  manif::SE3d T_map_odom_{manif::SE3d::Identity()};
  manif::SE3d T_out_{manif::SE3d::Identity()};  // what is published
  double slew_t_{0.0}, slew_r_{0.0};
  manif::SE3d extrinsic_{manif::SE3d::Identity()};
  Matrix6d P_{Matrix6d::Identity()};
  Matrix6d q_density_{Matrix6d::Identity() * 1e-4};
  Matrix6d q_distance_{Matrix6d::Zero()};
  double nis_threshold_{16.81};  // chi2_6(0.99)
  double nis_threshold_pos_{11.34};  // chi2_3(0.99)
  double nis_threshold_yaw_{6.63};   // chi2_1(0.99)
  double max_heading_residual_{M_PI};  // no limit until one is set
  double max_correction_t_{0.0}, max_correction_r_{0.0};  // 0 = unclamped
  Eigen::Vector3d pivot_{Eigen::Vector3d::Zero()};
  bool initialized_{false};
  double adaptive_r_alpha_{0.0};
  std::array<double, 5> adaptive_r_scale_{{1,1,1,1,1}};
  int iekf_iterations_{1};
  double robust_k_{0.0};
  double ins_bias_std_{0.0};
  bool bias_initialized_{false};
  Eigen::Vector3d ins_bias_{Eigen::Vector3d::Zero()};
  Eigen::Matrix<double, 6, 3> bias_cross_{Eigen::Matrix<double, 6, 3>::Zero()};
  Eigen::Matrix3d bias_cov_{Eigen::Matrix3d::Zero()};
};

}  // namespace se3_global_fusion
