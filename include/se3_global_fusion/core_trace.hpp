#pragma once
// Lossless, callback-ordered inputs at the FusionCore boundary. This is not a
// bag decoder: projection, source validity, INS pairing and LIO rebasing have
// already happened. Rows must never be sorted by sensor timestamp.
#include <fstream>
#include <cstdlib>
#include "replay_build_id.hpp"
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>
#include "se3_global_fusion/fusion_core.hpp"
#include "se3_global_fusion/output_guard.hpp"

namespace se3_global_fusion {
struct CoreEvent {
  int kind; // 0 LIO, 1 fix, 2 course, 3 INS, 4 INS heading
  double t;
  std::vector<double> values;
  bool apply(FusionCore & core) const {
    auto pose = [&] { return manif::SE3d(Eigen::Vector3d(values[0], values[1], values[2]),
      Eigen::Quaterniond(values[6], values[3], values[4], values[5])); };
    switch (kind) {
      case 0: return core.addLio(t, pose());
      case 1: core.addFix({t, Eigen::Vector3d(values[0], values[1], values[2]),
                            Eigen::Vector3d(values[3], values[4], values[5]), values[6] != 0}); break;
      case 3: {
        Matrix6d R;
        for (int i=0; i<6; ++i) for (int j=0; j<6; ++j) R(i,j)=values[7+i*6+j];
        core.addIns({t, pose(), R}); break;
      }
      default: {
        Course c{t, values[0], values[1], values[2]};
        if (kind == 2) core.addCourse(c);
        else core.addInsHeading(c);
      }
    }
    return true;
  }
  manif::SE3d lio() const {
    return manif::SE3d(Eigen::Vector3d(values[0], values[1], values[2]),
      Eigen::Quaterniond(values[6], values[3], values[4], values[5]));
  }
};

class CoreTrace {
  std::ofstream out_;
  size_t count_{0};
  void start(int kind, double t) { out_ << kind << ',' << t; ++count_; }
  void pose(const manif::SE3d & p) { for (double v : p.coeffs()) out_ << ',' << v; }
public:
  void open(const std::string & path) {
    out_.open(path);
    if (!out_) throw std::runtime_error("cannot open core trace: " + path);
    out_ << std::setprecision(17) << "core_trace_v2\n";
  }
  ~CoreTrace() { if (out_.is_open()) out_ << "end," << count_ << '\n'; }
  void lio(double t, const manif::SE3d & p) {
    if (!out_.is_open()) return;
    start(0,t); pose(p); out_ << '\n';
  }
  void fix(const Fix & f) {
    if (!out_.is_open()) return;
    start(1,f.t);
    for (double v : f.p) out_ << ',' << v;
    for (double v : f.sd) out_ << ',' << v;
    out_ << ',' << f.recovery_valid;
    out_ << '\n';
  }
  void course(int kind, const Course & c) {
    if (!out_.is_open()) return;
    start(kind,c.t); out_ << ',' << c.yaw << ',' << c.sd << ',' << c.speed << '\n';
  }
  void ins(const InsPose & p) {
    if (!out_.is_open()) return;
    start(3,p.t); pose(p.pose);
    for (int i=0; i<6; ++i) for (int j=0; j<6; ++j) out_ << ',' << p.R(i,j);
    out_ << '\n';
  }
  static std::vector<CoreEvent> read(const std::string & path) {
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in,line) || line != "core_trace_v2")
      throw std::runtime_error("missing core_trace_v2 header");
    std::vector<CoreEvent> events;
    bool ended=false;
    while (std::getline(in,line)) {
      if (line == "end," + std::to_string(events.size())) { ended=true; break; }
      std::istringstream row(line);
      std::string cell;
      std::vector<double> columns;
      while (std::getline(row, cell, ',')) {
        // stod throws ERANGE for representable subnormals. strtod preserves
        // those inputs (and NaN/Inf observations for the core to reject).
        char * end=nullptr;
        const double value=std::strtod(cell.c_str(), &end);
        if (end==cell.c_str() || end!=cell.c_str()+cell.size())
          throw std::runtime_error("malformed core event number");
        columns.push_back(value);
      }
      if (columns.size()<2 || !std::isfinite(columns[0]) || columns[0]<0 ||
          columns[0]>4 || columns[0]!=std::floor(columns[0]))
        throw std::runtime_error("invalid core event kind");
      CoreEvent event{static_cast<int>(columns[0]), columns[1],
                      std::vector<double>(columns.begin()+2, columns.end())};
      const size_t lengths[] = {7,7,3,43,3};
      if (event.values.size() != lengths[event.kind] || line.back()==',')
        throw std::runtime_error("malformed core event");
      if (event.kind==1 && event.values[6]!=0 && event.values[6]!=1)
        throw std::runtime_error("invalid recovery_valid flag");
      events.push_back(std::move(event));
    }
    if (!ended || events.empty() || std::getline(in,line))
      throw std::runtime_error("incomplete core trace (missing/count-mismatched footer or trailing data)");
    return events;
  }
};

// Shared current publication target. Translation follows the internal estimate;
// orientation retains the legacy output blend. No estimator mutation here.
inline manif::SE3d publicationTarget(const FusionCore & core, const OutputGuard & guard,
                                    const manif::SE3d & L) {
  const auto internal_pose = core.filter.alignment() * L;
  const auto legacy = core.filter.publishedAlignment();
  return guard.enabled() ?
    manif::SE3d(internal_pose.translation(), (legacy*L).quat()) * L.inverse() : legacy;
}
inline manif::SE3d guardedAlignment(const FusionCore & core, OutputGuard & guard,
                                   double t, const manif::SE3d & L) {
  return guard.apply(t, L, publicationTarget(core, guard, L));
}
} // namespace se3_global_fusion
