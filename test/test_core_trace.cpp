// Writer/reader contract, including arrival disorder and current publication target.
#include <cassert>
#include <filesystem>
#include <limits>
#include "se3_global_fusion/core_trace.hpp"
using namespace se3_global_fusion;

int main(int argc, char ** argv) {
  assert(argc == 2);
  const std::string path=argv[1];
  const manif::SE3d L(Eigen::Vector3d(12345.123456789012, -42.09876543210987, .125),
    Eigen::Quaterniond(Eigen::AngleAxisd(.12345678901234567, Eigen::Vector3d::UnitZ())));
  const Fix f{1.25, Eigen::Vector3d(3.1234567890123456, -2.2345678901234567, 1),
              Eigen::Vector3d(.15, .25, .3), false};
  Matrix6d R=Matrix6d::Identity() * .12345678901234567;
  R(0,1)=R(1,0)=.01234567890123456;
  const InsPose ins{1.5, L, R};
  const Course c{1.3, .12345678901234567, .2, 12.345678901234567};
  const Course invalid{1.6, std::numeric_limits<double>::quiet_NaN(), .2, 1};
  const Course tiny{1.8, .1, std::numeric_limits<double>::denorm_min(), 1};
  {
    CoreTrace writer;
    writer.open(path);
    writer.lio(1, L);
    writer.lio(2, L);
    writer.ins(ins);
    writer.fix(f); // arrival order is NOT timestamp order
    writer.course(2, c);
    writer.course(4, c);
    writer.course(2, invalid); // the F09/F05 rejection must survive capture
    writer.course(2, tiny);
  }
  const auto events=CoreTrace::read(path);
  assert(events.size()==8 && events[3].t==f.t && events[3].values[6]==0);
  assert(events[0].lio().coeffs()==L.coeffs());
  assert(events[2].values[7]==ins.R(0,0) && events[4].values[0]==c.yaw);
  for (int i=0; i<6; ++i) for (int j=0; j<6; ++j)
    assert(events[2].values[7+6*i+j]==R(i,j));
  assert(std::isnan(events[6].values[0]));
  assert(events[7].values[1]==tiny.sd);
  FusionCore live, replay;
  live.cfg.use_course = replay.cfg.use_course = false;
  live.cfg.use_ins_pose = replay.cfg.use_ins_pose = true;
  live.addLio(1, L); live.addLio(2, L); live.addIns(ins); live.addFix(f);
  live.addCourse(c); live.addInsHeading(c); live.addCourse(invalid);
  live.addCourse(tiny);
  for (const auto & e: events) e.apply(replay);
  assert(live.filter.initialized() && replay.filter.initialized());
  assert(live.filter.alignment().coeffs()==replay.filter.alignment().coeffs());
  assert(live.filter.augmentedCovariance()==replay.filter.augmentedCovariance());
  assert(live.invalid_dropped==replay.invalid_dropped && live.invalid_dropped>0);
  assert(live.accepted==replay.accepted && live.rewinds==replay.rewinds);
  OutputGuard guard;
  assert(publicationTarget(live, guard, L).coeffs()==live.filter.publishedAlignment().coeffs());
  guard.speed=guard.acceleration=1;
  const auto expected=manif::SE3d((live.filter.alignment()*L).translation(),
    (live.filter.publishedAlignment()*L).quat())*L.inverse();
  assert(publicationTarget(live, guard, L).coeffs()==expected.coeffs());
  std::filesystem::remove(path);
}
