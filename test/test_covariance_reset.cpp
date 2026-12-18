// Covariance must describe Log(Exp(error) Exp(-injected_step)), not the old
// additive tangent coordinates. Differentiate that map independently of the
// implementation's closed-form SE(3) Jacobian. No ROS runtime.
#include <cassert>
#include <cmath>
#include <cstdio>
#include "se3_global_fusion/se3_filter.hpp"
using namespace se3_global_fusion;

Matrix6d resetDerivative(const Vector6d & step)
{
  Matrix6d J;
  const auto inverse = manif::SE3Tangentd(step).exp().inverse();
  for (int i = 0; i < 6; ++i) {
    Vector6d plus = step, minus = step;
    // 1e-4 avoids cancellation in the vendored Exp's (1-cos(theta))/theta^2
    // at zero rotation, while central-difference truncation stays negligible.
    constexpr double eps = 1e-4;
    plus(i) += eps; minus(i) -= eps;
    J.col(i) = ((manif::SE3Tangentd(plus).exp()*inverse).log().coeffs() -
      (manif::SE3Tangentd(minus).exp()*inverse).log().coeffs())/(2*eps);
  }
  return J;
}

void check(int observation, bool joint, bool iterated)
{
  const auto I = manif::SE3d::Identity();
  const manif::SE3d initial(Eigen::Vector3d(12, -8, 3), Eigen::Quaterniond::Identity());
  Se3Filter f;
  Matrix6d P0 = Matrix6d::Identity();
  P0.diagonal() << .8, 1.1, 1.4, .3, .5, .7;
  f.initialize(initial, I, P0);
  if (joint) {
    f.setInsBiasStd(.02);
    assert(f.updateInsBias(initial, I, Matrix6d::Identity()).accepted);
  }
  if (iterated) f.setIekfIterations(3);
  const int n = joint ? 9 : 6;
  const int m = observation == 0 ? 6 : observation == 1 ? 3 : 1;
  const Eigen::MatrixXd prior = joint ? f.augmentedCovariance() : Eigen::MatrixXd(f.covariance());
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, n);
  Eigen::VectorXd residual(m);
  if (observation == 0) {
    H.leftCols(6).setIdentity(); residual << .6, -.3, .4, .2, -.15, .3;
  } else if (observation == 1) {
    H.leftCols(3).setIdentity(); residual << .6, -.3, .4;
  } else {
    H(0, 5) = 1; residual << .4;
  }
  const Eigen::MatrixXd R = .4*Eigen::MatrixXd::Identity(m, m);
  const Eigen::MatrixXd K = prior*H.transpose()*(H*prior*H.transpose()+R).inverse();
  const Eigen::VectorXd delta = K*residual;
  const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n)-K*H;
  const Eigen::MatrixXd joseph = A*prior*A.transpose()+K*R*K.transpose();
  Eigen::MatrixXd G = Eigen::MatrixXd::Identity(n, n);
  G.topLeftCorner(6, 6) = resetDerivative(delta.head<6>());
  const Eigen::MatrixXd expected = G*joseph*G.transpose();
  UpdateResult result;
  if (observation == 0) {
    const manif::SE3d shift(initial.translation(), Eigen::Quaterniond::Identity());
    result = f.update(shift*manif::SE3Tangentd(Vector6d(residual)).exp()*shift.inverse()*initial,
      I, R);
  } else if (observation == 1) {
    result = f.updatePosition(initial.translation()+residual, I, R);
  } else {
    result = f.updateHeading(residual(0), I, R(0, 0));
  }
  assert(result.accepted);
  const Eigen::MatrixXd actual = joint ? f.augmentedCovariance() : Eigen::MatrixXd(f.covariance());
  const double error = (actual-expected).norm();
  std::printf("observation=%d joint=%d iterated=%d covariance error=%.9g\n", observation, joint, iterated, error);
  std::fflush(stdout);
  assert((expected-joseph).norm() > 1e-3);  // Nontrivial reset, fails the old implementation.
  assert(error < 2e-8);
  assert(Se3Filter::validCovariance(actual));
  const auto shift = manif::SE3d(initial.translation(), Eigen::Quaterniond::Identity());
  const Vector6d injected = (shift.inverse()*f.alignment()*initial.inverse()*shift).log().coeffs();
  assert((injected-delta.head<6>()).norm() < 1e-8);
  if (joint) assert((f.insBias()-delta.tail<3>()).norm() < 1e-8);
}

int main()
{
  for (bool joint : {false, true}) {
    for (int observation = 0; observation < 3; ++observation) check(observation, joint, false);
    // At level attitude, a pure yaw correction has the exact H=[0,...,1].
    // This also covers the independent iteratedUpdate injection site.
    check(2, joint, true);
  }
}
