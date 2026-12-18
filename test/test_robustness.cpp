// Fixed regressions from the independent F01--F12 campaign. Checks stay active
// in Release; invoke one case per CTest process so failures remain independent.
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>
#include "se3_global_fusion/fusion_core.hpp"
#include "se3_global_fusion/output_guard.hpp"
#include "se3_global_fusion/lio_guard.hpp"
using namespace se3_global_fusion;
const auto I = manif::SE3d::Identity();
const double bad_nan = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();
manif::SE3d px(double x) {return manif::SE3d(Eigen::Vector3d(x,0,0), Eigen::Quaterniond::Identity());}
Se3Filter seeded() {Se3Filter f; f.initialize(I,I,Matrix6d::Identity()); return f;}
FusionCore core() {
  FusionCore c; c.cfg.use_course=false; c.cfg.reinit_after=0;
  c.filter=seeded(); c.filter.setProcessNoise(Matrix6d::Identity());
  c.addLio(0,I); return c;
}
Fix fix(double t, double x=0) {return {t,Eigen::Vector3d(x,0,0),Eigen::Vector3d::Ones()};}
void same(const Se3Filter &a, const Se3Filter &b) {
  assert((a.alignment().coeffs()-b.alignment().coeffs()).norm()<1e-12);
  assert((a.augmentedCovariance()-b.augmentedCovariance()).norm()<1e-12);
  assert((a.insBias()-b.insBias()).norm()<1e-12);
}
void healthy(const Se3Filter &f) {
  assert(f.alignment().coeffs().allFinite());
  const Eigen::MatrixXd P=f.augmentedCovariance();
  assert(P.allFinite());
  assert((P-P.transpose()).norm()<1e-10);
  assert(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(P).eigenvalues().minCoeff()>-1e-10);
}
void f01() {
  for (bool bias : {false,true}) {
    auto a=core(), b=core();
    for (auto *c : {&a,&b}) {
      if (bias) {c->cfg.use_ins_pose=true; c->filter.setInsBiasStd(.02);
        c->filter.updateInsBias(I,I,Matrix6d::Identity());}
      c->addLio(2,I);
    }
    a.addFix(fix(1,.2));
    if (bias) {a.addIns({2,px(.4),Matrix6d::Identity()}); b.addIns({2,px(.4),Matrix6d::Identity()});}
    else {a.addFix(fix(2,.4)); b.addFix(fix(2,.4));}
    b.addFix(fix(1,.2));
    same(a.filter,b.filter);
    assert(a.accepted==b.accepted && a.rejected==b.rejected);
  }
}
// Exercise every arrival permutation with nonzero residuals, motion, adaptive
// measurement noise, all four streams, and both forms of covariance prediction.
void f01_permutations() {
  auto configured=[](int mode) {
    auto c=core();
    c.cfg.use_ins_pose=true; c.cfg.use_ins_heading=true; c.cfg.use_course=true;
    c.cfg.course_accel_sd=.1; c.cfg.course_velocity_sd=.1;
    c.filter.setInsBiasStd(.02);
    c.filter.setExtrinsic(manif::SE3d(Eigen::Vector3d(.2,-.1,.05),
      Eigen::Quaterniond(Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitZ()))));
    c.filter.updateInsBias(px(.2),I,Matrix6d::Identity());
    c.filter.setDistanceProcessNoise(.1*Matrix6d::Identity());
    if(mode==1) {c.filter.setAdaptiveRAlpha(.2); c.filter.setRobustK(2);}
    if(mode==2) c.filter.setIekfIterations(3);
    for(int i=1;i<=20;++i) c.addLio(i*.1,manif::SE3d(Eigen::Vector3d(i*.05,0,0),
      Eigen::Quaterniond(Eigen::AngleAxisd(i*.02,Eigen::Vector3d::UnitZ()))));
    return c;
  };
  auto send=[](FusionCore &c,int event,int mode) {
    if(event==0) c.addFix(fix(.5,mode==1 ? 10.3 : .3));
    if(event==1) c.addInsHeading({1,.03,.1,0});
    if(event==2) c.addCourse({1.5,.02,.1,10});
    if(event==3) c.addIns({2,px(1.3),Matrix6d::Identity()});
  };
  for(int mode=0;mode<3;++mode) {
    auto expected=configured(mode);
    for(int i=0;i<4;++i) send(expected,i,mode);
    std::array<int,4> permutation{{0,1,2,3}};
    do {
      auto actual=configured(mode);
      int callbacks=0;
      actual.on_update=[&](double,const UpdateResult &) {++callbacks;};
      for(int i:permutation) send(actual,i,mode);
      same(expected.filter,actual.filter); healthy(actual.filter);
      assert(expected.accepted==actual.accepted && expected.rejected==actual.rejected);
      assert(actual.last_fix_t==expected.last_fix_t && actual.last_heading_t==expected.last_heading_t);
      assert(callbacks==2);  // old observations never notify twice on rewind
    } while(std::next_permutation(permutation.begin(),permutation.end()));
  }
  // Equal-time ties use the existing queue-dispatch priority, including INS
  // suppression of its own heading. Arrival order cannot choose the priority.
  auto a=configured(0), b=configured(0);
  a.addIns({1,px(.7),Matrix6d::Identity()}); a.addFix(fix(1,.5));
  b.addFix(fix(1,.5)); b.addIns({1,px(.7),Matrix6d::Identity()});
  same(a.filter,b.filter);
  // A genuinely late observation outside the time/count bound is a no-op.
  auto old=core(); old.addLio(4,I); old.addFix(fix(1)); old.addFix(fix(4));
  const auto before=old.filter;
  old.addFix(fix(1.5)); same(before,old.filter);
  auto crowded=core(); crowded.addLio(2,I);
  for(int i=0;i<520;++i) crowded.addFix(fix(1+i*.001));
  const auto crowded_before=crowded.filter;
  crowded.addFix(fix(1.0005)); same(crowded_before,crowded.filter);
  // Rewind the consecutive-rejection counter as well as the filter covariance.
  a=core(); b=core();
  a.cfg.reinit_after=b.cfg.reinit_after=2;
  a.addLio(2,I); b.addLio(2,I);
  a.addFix(fix(1,100)); a.addFix(fix(1.5,100)); a.addFix(fix(2,100));
  b.addFix(fix(2,100)); b.addFix(fix(1.5,100)); b.addFix(fix(1,100));
  same(a.filter,b.filter); assert(a.reanchors==1 && a.reanchors==b.reanchors);
  assert(a.accepted==b.accepted && a.rejected==b.rejected);
  // Rewinding cannot undo output smoothing already presented to a consumer.
  a=core(); a.filter.setOutputBlendDuration(.5);
  a.addLio(2,I); a.addFix(fix(2,.4)); a.addLio(2.1,I);
  const auto published=a.filter.publishedAlignment();
  a.addFix(fix(1,.2));
  assert((published.coeffs()-a.filter.publishedAlignment().coeffs()).norm()==0);
  a.addLio(2.2,I); a.addLio(3,I);
  assert((a.filter.publishedAlignment().coeffs()-a.filter.alignment().coeffs()).norm()==0);
}

void f03() {
  auto a=core(), b=core();
  a.addFix(fix(1,.2)); a.addFix(fix(2,.4));
  b.addFix(fix(2,.4)); b.addFix(fix(1,.2));
  std::vector<double> order;
  b.on_update=[&](double t,const UpdateResult &) {order.push_back(t);};
  a.addLio(2,I); b.addLio(2,I);
  assert(order==std::vector<double>({1,2})); same(a.filter,b.filter);
  auto c=core(); c.addFix(fix(20)); c.addFix(fix(1)); c.addLio(1,I);
  assert(c.accepted==1);
}
void f02() {
  auto f=seeded(); f.setInsBiasStd(.02);
  f.updateInsBias(I,I,Matrix6d::Identity());
  assert(f.update(px(.1),I,.5*Matrix6d::Identity()).accepted);
  healthy(f);
  // Independent joint linear posterior: H=[I6,0], R=.5 I6.
  assert(std::abs(f.covariance()(0,0)-1./3)<1e-12);
  assert(std::abs(f.augmentedCovariance()(0,6)+1./3)<1e-12);
  assert(std::abs(f.augmentedCovariance()(6,6)-4./3)<1e-12);
  assert(std::abs(f.insBias().x()+.1/1.5)<1e-12);
}
void f04() {
  auto queued=core(); queued.addFix(fix(1,.2)); queued.addFix(fix(1,.2)); queued.addLio(1,I);
  assert(queued.accepted==1);
  auto c=core(); c.addLio(2,I); c.addFix(fix(1,1));
  const auto before=c.filter; const auto n=c.accepted;
  c.addFix(fix(1,1)); same(before,c.filter); assert(n==c.accepted);
  c.addFix(fix(2)); const auto after=c.filter;
  c.addFix(fix(1,1)); same(after,c.filter); assert(c.accepted==n+1);
}
void f05() {
  for (int mode=0;mode<4;++mode) {
    Se3Filter f;
    if(mode==0) f.initializePosition(Eigen::Vector3d(bad_nan,0,0),I,Matrix6d::Identity());
    if(mode==1) f.initialize(I,I,-Matrix6d::Identity());
    if(mode==2) f.initializePositionHeading(Eigen::Vector3d::Zero(),inf,I,Matrix6d::Identity());
    if(mode==3) f.initialize(px(bad_nan),I,Matrix6d::Identity());
    assert(!f.initialized()); healthy(f);
  }
  auto c=core(); c.cfg.reinit_after=5;
  for(int i=1;i<=5;++i) {c.addLio(i,I); c.addFix(fix(i,bad_nan));}
  assert(c.reanchors==0); healthy(c.filter);
  const auto before=c.filter;
  c.filter.initializePosition(Eigen::Vector3d::Zero(),px(bad_nan),Matrix6d::Identity());
  c.filter.initializePositionHeading(Eigen::Vector3d::Zero(),bad_nan,I,Matrix6d::Identity());
  c.filter.initialize(I,I,-Matrix6d::Identity());
  same(before,c.filter);
  FusionCore unseeded; unseeded.cfg.use_course=false; unseeded.addLio(0,I);
  unseeded.addFix(fix(0,bad_nan)); assert(!unseeded.filter.initialized());
  unseeded.addFix(fix(0)); assert(unseeded.filter.initialized());
}
void f06() {
  for (int mode=0;mode<5;++mode) for(int bad=0;bad<4;++bad) {
    auto f=seeded(); auto before=f;
    Matrix6d R=Matrix6d::Identity();
    if(bad==0) R(0,0)=-.5;
    if(bad==1) R(0,0)=bad_nan;
    if(bad==2) R(0,0)=inf;
    if(bad==3) R(0,1)=.5;
    UpdateResult r;
    if(mode==0) r=f.update(I,I,R);
    if(mode==1) r=f.updatePosition(Eigen::Vector3d::Zero(),I,R.topLeftCorner<3,3>());
    if(mode==2) {f.setIekfIterations(3); r=f.updatePosition(Eigen::Vector3d::Zero(),I,R.topLeftCorner<3,3>());}
    if(mode==3) {f.setInsBiasStd(.02); r=f.updateInsBias(I,I,R);}
    if(mode==4) {
      if(bad==3) continue;
      r=f.updateHeading(0,I,R(0,0));
    }
    assert(!r.accepted); same(before,f); healthy(f);
  }
  // Validation also precedes dispatch into an already initialized joint state.
  auto joint=seeded(); joint.setInsBiasStd(.02); joint.updateInsBias(I,I,Matrix6d::Identity());
  const auto before=joint; Matrix6d bad=Matrix6d::Identity(); bad(1,1)=-.25;
  assert(!joint.update(I,I,bad).accepted);
  assert(!joint.updatePosition(Eigen::Vector3d::Zero(),I,bad.topLeftCorner<3,3>()).accepted);
  assert(!joint.updateHeading(0,I,-.1).accepted);
  assert(!joint.updateInsBias(I,I,bad).accepted); same(before,joint);
  // Rank-deficient R is valid if the innovation is nonsingular.
  auto f=seeded(); Matrix6d R=Matrix6d::Identity(); R(0,0)=0;
  assert(f.update(I,I,R).accepted); healthy(f);
}
void f07() {
  auto f=seeded(); assert(f.update(I,I,Matrix6d::Zero()).accepted);
  const auto before=f;
  assert(!f.update(px(1),I,Matrix6d::Zero()).accepted); same(before,f);
  assert(!f.updatePosition(Eigen::Vector3d(1,0,0),I,Eigen::Matrix3d::Zero()).accepted);
  assert(!f.updateHeading(.1,I,0).accepted); same(before,f);
  f.setIekfIterations(3);
  assert(!f.updatePosition(Eigen::Vector3d(1,0,0),I,Eigen::Matrix3d::Zero()).accepted);
  same(before,f);
  f.setInsBiasStd(.02); assert(f.updateInsBias(I,I,Matrix6d::Zero()).accepted);
  const auto joint=f;
  assert(!f.updateInsBias(px(1),I,Matrix6d::Zero()).accepted); same(joint,f);
}
void f08() {
  auto f=seeded(); const auto before=f;
  assert(!f.updateHeading(inf,I,.1).accepted); same(before,f);
  f.updateHeading(1e20,I,.1); healthy(f);
  f.updateHeading(-1e20,I,.1); healthy(f);
  f.updateHeading(std::numeric_limits<double>::max(),I,.1); healthy(f);
}
void f09() {
  for(double t : {bad_nan,inf,-inf}) {
    FusionCore c; c.cfg.use_course=false; c.addLio(0,I); c.addLio(2,I);
    c.addFix(fix(t)); c.addFix(fix(1)); assert(c.filter.initialized()); healthy(c.filter);
    c.cfg.use_ins_pose=true; c.cfg.use_ins_heading=true; c.cfg.use_course=true;
    c.addIns({t,I,Matrix6d::Identity()}); c.addInsHeading({t,0,.1,0}); c.addCourse({t,0,.1,10});
    c.addIns({2,I,Matrix6d::Identity()}); assert(c.accepted==1); healthy(c.filter);
  }
}
void f10() {
  for(int mode=0;mode<4;++mode) {
    auto f=seeded(); const auto before=f;
    if(mode==0) f.predict(inf,I);
    if(mode==1) f.predict(.1,I,inf);
    if(mode==2) f.predict(.1,px(bad_nan));
    if(mode==3) f.setPivot(Eigen::Vector3d(bad_nan,0,0));
    same(before,f); healthy(f);
  }
  auto c=core(); assert(!c.addLio(bad_nan,I)); assert(!c.addLio(inf,I));
  assert(!c.addLio(1,px(bad_nan))); assert(c.addLio(1,I));
}
void f11() {
  for(bool enabled : {false,true}) {
    OutputGuard g; if(enabled) {g.speed=2;g.acceleration=1;}
    assert(g.apply(bad_nan,I,px(bad_nan)).coeffs().allFinite());
    g.apply(0,I,px(2));
    assert(g.apply(.1,I,px(bad_nan)).coeffs().allFinite());
    assert(g.apply(.2,px(bad_nan),I).coeffs().allFinite());
    g.reset(.3,px(bad_nan)); assert(g.output().coeffs().allFinite());
  }
}
void f12() {
  auto f=seeded(); f.setOutputBlendDuration(.5);
  f.updatePosition(Eigen::Vector3d(.1,0,0),I,Eigen::Matrix3d::Identity());
  f.advanceOutput(1,I); const auto before=f.publishedAlignment();
  f.advanceOutput(bad_nan,I); assert(f.publishedAlignment().coeffs().allFinite());
  assert((f.publishedAlignment().coeffs()-before.coeffs()).norm()==0);
  f.advanceOutput(inf,I); f.advanceOutput(1.1,px(bad_nan));
  assert(f.publishedAlignment().coeffs().allFinite());
  f.advanceOutput(2,I); assert((f.publishedAlignment().coeffs()-f.alignment().coeffs()).norm()==0);
}
void f13() {
  LioGuard g; g.jump_m=1; manif::SE3d out=I;
  assert(g.accept(0,I,out)==LioGuard::Accepted);
  g.accept(std::numeric_limits<double>::denorm_min(),px(.1),out);
  g.accept(.1,px(100),out);
  assert(out.coeffs().allFinite() && out.translation().norm()<2);
  // Rejecting the unrepresentable velocity leaves the prior timestamp/frame.
  LioGuard atomic; atomic.jump_m=1; out=I;
  atomic.accept(0,I,out);
  assert(atomic.accept(std::numeric_limits<double>::denorm_min(),px(.1),out)==LioGuard::Invalid);
  assert(out.translation().norm()==0 && !atomic.rebased());
  assert(atomic.accept(.1,px(.1),out)==LioGuard::Accepted);
  assert(std::abs(out.translation().x()-.1)<1e-12);
}

int main(int argc,char **argv) {
  assert(argc==2);
  const char *names[]={"F01","F03","F02","F04","F05","F06","F07","F08","F09","F10","F11","F12","F13"};
  void (*tests[])()={f01,f03,f02,f04,f05,f06,f07,f08,f09,f10,f11,f12,f13};
  for(int i=0;i<13;++i) if(!std::strcmp(argv[1],names[i])) {tests[i](); if(i==0) f01_permutations(); return 0;}
  return 2;
}
