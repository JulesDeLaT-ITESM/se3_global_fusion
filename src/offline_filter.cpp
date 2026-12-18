// Replay logged inputs through the same FusionCore the node runs, in seconds.
//
// The node logs lio.csv, gnss.csv and gpsvel.csv in these formats (and so do
// scripts/zfix_to_lio.py, dump_gnss.py, dump_gpsvel.py). The three streams are
// merged by ARRIVAL time and fed to the core in that order, exactly as the node
// receives them: a fix or course arrives at its stamp, a LIO pose at its stamp
// plus --lio-latency. -0.06 is what the live chain measured on the Porsche
// rehearsal (the pose arrives before the fix of the same instant); the order
// can affect startup, admission and publication despite bounded rewind. CSV
// merging is a deterministic simulation, not reconstruction of ROS arrival order.
// --events core_trace.csv --config core_trace.args preserves recorded core input
// order instead. --paired-guard speed acceleration runs OFF/ON/OFF-repeat in one
// process, sharing the same immutable event vector; outputs go under --out.
//
// Usage:
//   offline_filter <csv_dir> [--out <dir>] [--lio-latency s]
//                  [--q-pos a b c] [--q-rot-deg a b c] [--r-scale k] [--r-min m]
//                  [--qd-pos a b c] [--qd-rot-deg a b c]  (std per sqrt(m))
//                  [--course-velocity-std m/s] [--course-accel-std-deg deg/(m/s^2)]
//                  [--gnss-z-r-scale k] [--lio-time-offset s]
//                  [--defer-position-seed] [--output-blend-s seconds]
//                  [--ins-bias-std m/sqrt(s)] [--robust-k k]
//                  [--iekf-iterations n] [--adaptive-r-alpha fraction]
//                  [--nis-pos t] [--nis-yaw t] [--reinit-after n]
//                  [--no-heading] [--heading-min-speed v] [--heading-std-deg s]
//                  [--heading-offset-deg d] [--heading-max-resid-deg d]
//                  [--heading-max-dt s] [--extrinsic-xyz x y z]
//                  [--extrinsic-rpy-deg r p y] [--max-corr-m m] [--max-corr-deg d]
//                  [--drop-start s --drop-end s] [--ins ins.csv]
//
// --drop-* blanks every fix and course in that window (seconds from the first
// fix): a GNSS outage, the LIO runs open loop.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "se3_global_fusion/fusion_core.hpp"
#include "se3_global_fusion/core_trace.hpp"
#include <array>
#include <filesystem>
#include <iomanip>

using namespace se3_global_fusion;

namespace
{

constexpr double kD2r = M_PI / 180.0;

// Rows of doubles; a truncated final row (a killed run) ends the read.
std::vector<std::vector<double>> readCsv(const std::string & path, size_t min_cols)
{
  std::ifstream f(path);
  if (!f) {
    std::cerr << "cannot open " << path << '\n';
    std::exit(1);
  }
  std::vector<std::vector<double>> rows;
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::vector<double> v;
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      try {v.push_back(std::stod(cell));} catch (...) {break;}
    }
    if (v.size() >= min_cols) {rows.push_back(v);}
  }
  return rows;
}

manif::SE3d fromRpy(double x, double y, double z, double roll, double pitch, double yaw)
{
  const Eigen::Quaterniond q =
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  return manif::SE3d(Eigen::Vector3d(x, y, z), q);
}

Eigen::Vector3d toRpy(const Eigen::Quaterniond & q)
{
  const double sinr = 2.0 * (q.w() * q.x() + q.y() * q.z());
  const double cosr = 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y());
  double sinp = 2.0 * (q.w() * q.y() - q.z() * q.x());
  sinp = std::max(-1.0, std::min(1.0, sinp));
  const double siny = 2.0 * (q.w() * q.z() + q.x() * q.y());
  const double cosy = 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
  return {std::atan2(sinr, cosr), std::asin(sinp), std::atan2(siny, cosy)};
}

struct Event
{
  double arrival;
  int kind;  // 0 LIO, 1 fix, 2 course, 3 INS (paired nav/attitude)
  size_t i;
};

int pairedReplay(const FusionCore & configured, const std::vector<CoreEvent> & events,
                 const std::string & out, double speed, double acceleration) {
  std::filesystem::create_directories(out);
  std::array<FusionCore, 3> cores{configured, configured, configured};
  std::array<OutputGuard, 3> guards;
  guards[1].speed = speed;
  guards[1].acceleration = acceleration;
  std::array<std::ofstream, 3> traces;
  const char * names[] = {"off", "on", "repeat"};
  for (int arm=0; arm<3; ++arm) {
    traces[arm].open(out + "/" + names[arm] + ".csv");
    if (!traces[arm]) throw std::runtime_error("cannot open paired recovery trace");
    traces[arm] << std::setprecision(17) << "stamp";
    for (const char * axis : {"x", "y", "z", "qw", "qx", "qy", "qz"})
      traces[arm] << ",internal_" << axis;
    for (const char * axis : {"x", "y", "z"}) traces[arm] << ",bias_" << axis;
    for (int i=0; i<9; ++i) for (int j=0; j<9; ++j) traces[arm] << ",p" << i << j;
    for (const char * axis : {"x", "y", "z"}) traces[arm] << ",published_" << axis;
    traces[arm] << '\n';
  }
  std::array<size_t, 3> rows{};
  double maximum=0, repeat_maximum=0, output_difference=0;
  size_t checkpoints=0;
  for (const auto & event : events) {
    std::array<manif::SE3d, 3> published;
    std::array<bool, 3> emitted{};
    for (int arm=0; arm<3; ++arm) {
      auto & core=cores[arm];
      if (event.apply(core) && event.kind == 0) {
        if (core.filter.initialized()) {
          const auto L=event.lio();
          const auto internal=core.filter.alignment()*L;
          published[arm]=guardedAlignment(core, guards[arm], event.t, L)*L;
          emitted[arm]=true;
          auto & stream=traces[arm];
          const auto q=internal.quat();
          stream << event.t;
          for (double v : internal.translation()) stream << ',' << v;
          stream << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
          for (double v : core.filter.insBias()) stream << ',' << v;
          const auto covariance=core.filter.augmentedCovariance();
          for (int i=0; i<9; ++i) for (int j=0; j<9; ++j) stream << ',' << covariance(i,j);
          for (double v : published[arm].translation()) stream << ',' << v;
          stream << '\n'; ++rows[arm];
        }
      }
    }
    if (emitted[0] != emitted[1] || emitted[0] != emitted[2])
      throw std::runtime_error("paired output samples diverged");
    if (emitted[0]) output_difference=std::max(output_difference,
      (published[0].translation()-published[1].translation()).norm());
    // Compare after EVERY input and publication, not just CSV output samples.
    for (int arm=1; arm<3; ++arm) {
      const auto & a=cores[0]; const auto & b=cores[arm];
      if (a.filter.initialized()!=b.filter.initialized() || a.accepted!=b.accepted ||
          a.rejected!=b.rejected || a.reanchors!=b.reanchors || a.rewinds!=b.rewinds ||
          a.late_dropped!=b.late_dropped || a.duplicate_dropped!=b.duplicate_dropped ||
          a.invalid_dropped!=b.invalid_dropped || a.last_fix_t!=b.last_fix_t ||
          a.last_heading_t!=b.last_heading_t)
        throw std::runtime_error("paired core decisions diverged");
      if (!a.filter.initialized()) continue;
      const auto A=a.filter.augmentedCovariance(), B=b.filter.augmentedCovariance();
      if (A.rows()!=B.rows()) throw std::runtime_error("paired bias initialization diverged");
      if (!A.allFinite() || !B.allFinite() || !a.filter.alignment().coeffs().allFinite() ||
          !b.filter.alignment().coeffs().allFinite() || !a.filter.insBias().allFinite() ||
          !b.filter.insBias().allFinite()) throw std::runtime_error("nonfinite paired state");
      double d=std::max({(A-B).cwiseAbs().maxCoeff(),
        (a.filter.alignment().coeffs()-b.filter.alignment().coeffs()).cwiseAbs().maxCoeff(),
        (a.filter.insBias()-b.filter.insBias()).cwiseAbs().maxCoeff(),
        (a.filter.pivot()-b.filter.pivot()).cwiseAbs().maxCoeff()});
      auto & bound=arm==1 ? maximum : repeat_maximum;
      bound=std::max(bound,d);
    }
    if (cores[0].filter.initialized()) ++checkpoints;
  }
  if (!rows[0] || !checkpoints) throw std::runtime_error("paired replay has no initialized output");
  for (auto & stream : traces) { stream.flush(); if (!stream) throw std::runtime_error("paired trace write failed"); }
  std::ofstream result(out + "/paired.json");
  if (!result) throw std::runtime_error("cannot open paired summary");
  result << std::setprecision(17)
    << "{\"build_id\":\"" << SE3_REPLAY_BUILD_ID << "\",\"mode\":\"single_process_core_trace\",\"events\":" << events.size()
    << ",\"checkpoints\":" << checkpoints << ",\"rows\":" << rows[0]
    << ",\"internal_same_stamps\":true,\"repeat_max_abs_difference\":" << repeat_maximum
    << ",\"internal_state_covariance_max_abs_difference\":" << maximum
    << ",\"published_position_max_difference_m\":" << output_difference
    << ",\"guard_speed\":" << speed << ",\"guard_acceleration\":" << acceleration
    << ",\"bound\":0,\"status\":\"" << (maximum==0 && repeat_maximum==0 ? "PASS" : "FAIL") << "\"}\n";
  result.flush();
  if (!result) throw std::runtime_error("paired summary write failed");
  return maximum==0 && repeat_maximum==0 ? 0 : 1;
}

}  // namespace

int run(int raw_argc, char ** raw_argv)
{
  bool has_events=false, has_config=false;
  for (int i=2; i<raw_argc; ++i) {
    has_events = has_events || std::string(raw_argv[i])=="--events";
    has_config = has_config || std::string(raw_argv[i])=="--config";
  }
  if (has_events && !has_config) throw std::runtime_error("--events requires recorded --config");
  if (has_events) {
    for (int i=2; i<raw_argc; ++i) {
      const std::string option=raw_argv[i];
      if (option=="--events" || option=="--config" || option=="--out") ++i;
      else if (option=="--paired-guard") i+=2;
      else throw std::runtime_error("core tuning overrides are not allowed with a recorded transcript");
    }
  }
  // A node-written config consists solely of existing CLI tokens. Append the
  // explicit command last so it can select outputs/arms without changing input.
  std::vector<std::string> args;
  for (int i=0; i<std::min(raw_argc,2); ++i) args.emplace_back(raw_argv[i]);
  for (int i=2; i<raw_argc; ++i) {
    if (std::string(raw_argv[i]) == "--config") {
      if (++i == raw_argc) throw std::runtime_error("missing --config path");
      std::ifstream config(raw_argv[i]);
      if (!config) throw std::runtime_error("cannot read core configuration");
      std::string token;
      if (!(config >> token) || token != "core_trace_config_v2")
        throw std::runtime_error("missing core_trace_config_v2 header");
      if (!(config >> token) || token != SE3_REPLAY_BUILD_ID)
        throw std::runtime_error("recorded node / offline build identity mismatch");
      while (config >> token && token != "end") args.push_back(token);
      if (token != "end" || (config >> token)) throw std::runtime_error("incomplete core configuration");
    }
  }
  for (int i=2; i<raw_argc; ++i) {
    if (std::string(raw_argv[i]) == "--config") ++i;
    else args.emplace_back(raw_argv[i]);
  }
  std::vector<char *> argv;
  for (auto & arg : args) argv.push_back(arg.data());
  const int argc=static_cast<int>(argv.size());
  if (argc < 2) {
    std::cerr << "usage: offline_filter <csv_dir> [options]\n";
    return 1;
  }
  const std::string dir = argv[1];
  std::string out_dir = dir, ins_path, events_path;
  double paired_speed=0, paired_acceleration=0;
  bool paired=false;
  double lio_latency = -0.06;
  double lio_time_offset = 0.0;  // sensor stamp calibration, not arrival latency
  double qp[3] = {0.05, 0.05, 0.05}, qr[3] = {0.10, 0.10, 0.50};
  double qdp[3] = {0, 0, 0}, qdr[3] = {0, 0, 0};
  double r_scale = 1.0, r_min = 0.1, nis_pos = 11.34, nis_yaw = 6.63, nis_pose=16.81;
  double heading_max_resid_deg = 30.0, max_corr_m = 0.0, max_corr_deg = 0.0;
  double exyz[3] = {0, 0, 0}, erpy[3] = {0, 0, 0};
  double drop_start = 0.0, drop_end = -1.0;
  double output_blend_s = 0.0, ins_bias_std = 0.0, robust_k = 0.0, adaptive_r_alpha = 0.0;
  int iekf_iterations = 1;
  FusionConfig cfg;
  cfg.heading_sd_min = 5.0 * kD2r;

  auto three = [&](int & i, double * dst) {
      for (int k = 0; k < 3; ++k) {dst[k] = std::atof(argv.at(++i));}
    };
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--events") {events_path = argv.at(++i);}
    else if (a == "--paired-guard") {
      paired=true; paired_speed=std::stod(argv.at(++i)); paired_acceleration=std::stod(argv.at(++i));
      if (!std::isfinite(paired_speed) || !std::isfinite(paired_acceleration) || paired_speed<=0 || paired_acceleration<=0)
        throw std::runtime_error("paired guard limits must be finite and positive");
    }
    else if (a == "--reanchor-offset") {
      if (std::stod(argv.at(++i)) != 0)
        throw std::runtime_error("transcript replay supports guard-only; reanchor requires clock/policy events");
    }
    else if (a == "--nis-pose") {nis_pose=std::stod(argv.at(++i));}
    else if (a == "--ins-heading-std-deg") {cfg.ins_heading_sd_min=std::stod(argv.at(++i))*kD2r;}
    else if (a == "--use-ins-pose") {cfg.use_ins_pose=true;}
    else if (a == "--use-ins-heading") {cfg.use_ins_heading=true;}
    else if (a == "--no-gnss") {cfg.use_gnss=false;}
    else if (a == "--out") {out_dir = argv.at(++i);}
    else if (a == "--ins") {ins_path = argv.at(++i); cfg.use_ins_pose = cfg.use_ins_heading = true;}
    else if (a == "--lio-latency") {lio_latency = std::atof(argv.at(++i));}
    else if (a == "--lio-time-offset") {lio_time_offset = std::atof(argv.at(++i));}
    else if (a == "--q-pos") {three(i, qp);}
    else if (a == "--q-rot-deg") {three(i, qr);}
    else if (a == "--qd-pos") {three(i, qdp);}
    else if (a == "--qd-rot-deg") {three(i, qdr);}
    else if (a == "--r-scale") {r_scale = std::atof(argv.at(++i));}
    else if (a == "--r-min") {r_min = std::atof(argv.at(++i));}
    else if (a == "--gnss-z-r-scale") {cfg.gnss_z_r_scale = std::atof(argv.at(++i));}
    else if (a == "--course-velocity-std") {cfg.course_velocity_sd = std::atof(argv.at(++i));}
    else if (a == "--course-accel-std-deg") {cfg.course_accel_sd = std::atof(argv.at(++i)) * kD2r;}
    else if (a == "--iekf-iterations") {iekf_iterations = std::atoi(argv.at(++i));}
    else if (a == "--adaptive-r-alpha") {adaptive_r_alpha = std::atof(argv.at(++i));}
    else if (a == "--robust-k") {robust_k = std::atof(argv.at(++i));}
    else if (a == "--ins-bias-std") {ins_bias_std = std::atof(argv.at(++i));}
    else if (a == "--output-blend-s") {output_blend_s = std::atof(argv.at(++i));}
    else if (a == "--nis-pos") {nis_pos = std::atof(argv.at(++i));}
    else if (a == "--nis-yaw") {nis_yaw = std::atof(argv.at(++i));}
    else if (a == "--reinit-after") {cfg.reinit_after = std::atoi(argv.at(++i));}
    else if (a == "--no-heading") {cfg.use_course = false;}
    else if (a == "--defer-position-seed") {cfg.defer_position_seed = true;}
    else if (a == "--heading-min-speed") {cfg.heading_min_speed = std::atof(argv.at(++i));}
    else if (a == "--heading-std-deg") {cfg.heading_sd_min = std::atof(argv.at(++i)) * kD2r;}
    else if (a == "--heading-offset-deg") {cfg.heading_offset = std::atof(argv.at(++i)) * kD2r;}
    else if (a == "--heading-max-resid-deg") {heading_max_resid_deg = std::atof(argv.at(++i));}
    else if (a == "--heading-max-dt") {cfg.heading_max_dt = std::atof(argv.at(++i));}
    else if (a == "--extrinsic-xyz") {three(i, exyz);}
    else if (a == "--extrinsic-rpy-deg") {three(i, erpy);}
    else if (a == "--max-corr-m") {max_corr_m = std::atof(argv.at(++i));}
    else if (a == "--max-corr-deg") {max_corr_deg = std::atof(argv.at(++i));}
    else if (a == "--drop-start") {drop_start = std::atof(argv.at(++i));}
    else if (a == "--drop-end") {drop_end = std::atof(argv.at(++i));}
    else {
      std::cerr << "unknown option " << a << '\n';
      return 1;
    }
  }

  const auto lio = events_path.empty() ? readCsv(dir + "/lio.csv", 7) : std::vector<std::vector<double>>{};            // t,x,y,z,roll,pitch,yaw
  const auto gnss = events_path.empty() ? readCsv(dir + "/gnss.csv", 9) : std::vector<std::vector<double>>{};          // t,x,y,z,ax,ay,az,mode,pos_valid
  const auto vel = cfg.use_course && events_path.empty() ?
    readCsv(dir + "/gpsvel.csv", 4) : std::vector<std::vector<double>>{};  // t,speed,course,std
  if (events_path.empty() && (lio.empty() || gnss.empty())) {
    std::cerr << "lio.csv or gnss.csv is empty\n";
    return 1;
  }

  const auto ins = ins_path.empty() ? std::vector<std::vector<double>>{} : readCsv(ins_path, 18);

  FusionCore core;
  core.cfg = cfg;
  Vector6d q;
  q << qp[0] * qp[0], qp[1] * qp[1], qp[2] * qp[2],
    std::pow(qr[0] * kD2r, 2), std::pow(qr[1] * kD2r, 2), std::pow(qr[2] * kD2r, 2);
  core.filter.setProcessNoise(q.asDiagonal());
  q << qdp[0] * qdp[0], qdp[1] * qdp[1], qdp[2] * qdp[2],
    std::pow(qdr[0] * kD2r, 2), std::pow(qdr[1] * kD2r, 2), std::pow(qdr[2] * kD2r, 2);
  core.filter.setDistanceProcessNoise(q.asDiagonal());
  core.filter.setNisThreshold(nis_pose);
  core.filter.setNisThresholdPosition(nis_pos);
  core.filter.setNisThresholdYaw(nis_yaw);
  core.filter.setMaxHeadingResidual(heading_max_resid_deg * kD2r);
  core.filter.setMaxCorrection(max_corr_m, max_corr_deg * kD2r);
  core.filter.setOutputBlendDuration(output_blend_s);
  core.filter.setInsBiasStd(ins_bias_std);
  core.filter.setRobustK(robust_k);
  core.filter.setAdaptiveRAlpha(adaptive_r_alpha);
  core.filter.setIekfIterations(iekf_iterations);
  core.filter.setExtrinsic(
    fromRpy(exyz[0], exyz[1], exyz[2], erpy[0] * kD2r, erpy[1] * kD2r, erpy[2] * kD2r));

  if (!events_path.empty()) {
    if (!paired) throw std::runtime_error("--events requires --paired-guard speed acceleration");
    std::filesystem::create_directories(out_dir);
    std::filesystem::remove(out_dir + "/paired.json"); // invalidate a previous attempt before parsing
    return pairedReplay(core, CoreTrace::read(events_path), out_dir, paired_speed, paired_acceleration);
  }
  if (paired) throw std::runtime_error("--paired-guard requires a recorded --events transcript");

  std::ofstream fused(out_dir + "/fused.csv"), nis(out_dir + "/nis.csv");
  fused.setf(std::ios::fixed); fused.precision(9);
  nis.setf(std::ios::fixed); nis.precision(9);
  fused << "t,x,y,z,roll,pitch,yaw,sx,sy,sz,sroll,spitch,syaw,"
        << "mo_x,mo_y,mo_z,mo_roll,mo_pitch,mo_yaw\n";
  nis << "t,nis,accepted,rx,ry,rz,rrx,rry,rrz\n";
  core.on_update = [&](double t, const UpdateResult & r) {
      nis << t << ',' << r.nis << ',' << (r.accepted ? 1 : 0);
      for (int i = 0; i < 6; ++i) {nis << ',' << r.residual(i);}
      nis << '\n';
    };
  core.on_seed = [&](double t) {std::printf("seeded at t+%.1f s\n", t - gnss.front()[0]);};

  // Merge the streams by arrival time.
  const double t0 = gnss.front()[0];
  auto blacked = [&](double t) {
      return drop_end > drop_start && t - t0 >= drop_start && t - t0 <= drop_end;
    };
  std::vector<Event> ev;
  ev.reserve(lio.size() + gnss.size() + vel.size());
  for (size_t i = 0; i < lio.size(); ++i) {ev.push_back({lio[i][0] + lio_latency, 0, i});}
  long invalid = 0, dropped = 0;
  for (size_t i = 0; i < gnss.size(); ++i) {
    if (gnss[i][8] == 0.0) {++invalid; continue;}  // the INS guessing, not a fix
    if (blacked(gnss[i][0])) {++dropped; continue;}
    ev.push_back({gnss[i][0], 1, i});
  }
  for (size_t i = 0; i < vel.size(); ++i) {
    if (!blacked(vel[i][0])) {ev.push_back({vel[i][0], 2, i});}
  }
  for (size_t i = 0; i < ins.size(); ++i) {ev.push_back({ins[i][0], 3, i});}
  std::stable_sort(ev.begin(), ev.end(), [](const Event & a, const Event & b) {
      return a.arrival < b.arrival;
    });

  double last_ins_pose = 0.0, last_ins_heading = 0.0;
  for (const Event & e : ev) {
    if (e.kind == 1) {
      const auto & g = gnss[e.i];
      Fix f{g[0], Eigen::Vector3d(g[1], g[2], g[3]), Eigen::Vector3d::Zero()};
      for (int k = 0; k < 3; ++k) {
        const double a = g[4 + k] > 0.0 ? g[4 + k] : 1.0;
        f.sd(k) = std::max(r_min, r_scale * a);
      }
      core.addFix(f);
    } else if (e.kind == 2) {
      const auto & v = vel[e.i];
      core.addCourse(Course{v[0], v[2], v[3], v[1]});
    } else if (e.kind == 3) {
      // dump_ins pairs nav with attitude within 10 ms. Arrival is t, sensor
      // time is t_hdr; use the same status checks, floors and 10 Hz cap as ROS.
      const auto & v = ins[e.i];
      const double t = v[1];
      if (!std::isfinite(t)) {continue;}
      if (v[17] != 0.0 && t - last_ins_heading >= 0.1 && std::isfinite(v[7])) {
        last_ins_heading = t;
        core.addInsHeading({t, v[7], std::isfinite(v[13]) ? v[13] : M_PI, 0.0});
      }
      if (v[14] >= 4 && v[15] != 0.0 && v[16] != 0.0 && v[17] != 0.0 &&
        t - last_ins_pose >= 0.1)
      {
        bool finite = true;
        for (int j = 2; j < 8; ++j) {finite = finite && std::isfinite(v[j]);}
        if (!finite) {continue;}
        last_ins_pose = t;
        Matrix6d R = Matrix6d::Zero();
        const double floors[] = {0.05, 0.05, 0.10, 0.2*kD2r, 0.2*kD2r, 0.3*kD2r};
        for (int j = 0; j < 6; ++j) {
          R(j,j) = std::max(std::isfinite(v[8+j]) ? v[8+j]*v[8+j] : 1e6,
            floors[j]*floors[j]);
        }
        core.addIns({t, fromRpy(v[2], v[3], v[4], v[5], v[6], v[7]), R});
      }
    } else {
      const auto & l = lio[e.i];
      const manif::SE3d L = fromRpy(l[1], l[2], l[3], l[4], l[5], l[6]);
      const double stamp = l[0] + lio_time_offset;
      if (!core.addLio(stamp, L) || !core.filter.initialized()) {continue;}
      // What the node publishes for this pose.
      const manif::SE3d T = core.filter.vehiclePose(L);
      const manif::SE3d & X = core.filter.publishedAlignment();
      const Eigen::Vector3d rpy = toRpy(T.quat()), mo = toRpy(X.quat());
      const Matrix6d & P = core.filter.covariance();
      fused << stamp << ',' << T.translation().x() << ',' << T.translation().y() << ','
            << T.translation().z() << ',' << rpy.x() << ',' << rpy.y() << ',' << rpy.z();
      for (int k = 0; k < 6; ++k) {fused << ',' << std::sqrt(std::max(0.0, P(k, k)));}
      fused << ',' << X.translation().x() << ',' << X.translation().y() << ','
            << X.translation().z() << ',' << mo.x() << ',' << mo.y() << ',' << mo.z() << '\n';
    }
  }

  std::printf(
    "lio %zu  fixes %zu (%ld invalid, %ld blacked out)  course %zu | "
    "accepted %ld  gated %ld  re-anchors %ld\n",
    lio.size(), gnss.size(), invalid, dropped, vel.size(),
    core.accepted, core.rejected, core.reanchors);
  return 0;
}

int main(int argc, char ** argv) {
  if (argc==2 && std::string(argv[1])=="--build-id") {
    std::cout << SE3_REPLAY_BUILD_ID << '\n'; return 0;
  }
  // Remove a prior certificate even when configuration parsing fails early.
  try {
    for (int i=1; i+1<argc; ++i)
      if (std::string(argv[i])=="--out") std::filesystem::remove(std::string(argv[i+1])+"/paired.json");
    return run(argc, argv);
  }
  catch (const std::exception & e) { std::cerr << "REFUSED: " << e.what() << '\n'; return 2; }
}
