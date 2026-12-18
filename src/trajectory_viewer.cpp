// Iridescence viewer for a fused run: the three trajectories together, plus the
// LiDAR scans placed at the fused pose of the same instant.
//
// The point of looking at this rather than the error tables: the tables say the
// fused solution sits ~1.6 m from the fixes, but they cannot say whether the map
// is *consistent*. Scans snapped to a drifting trajectory smear walls into
// ribbons; snapped to a good one they stack. The GNSS-only and LIO-only routes
// are drawn alongside so the failure each one has on its own is visible: the
// LIO route bends away vertically, the GNSS route is metre-noisy and drops out.
//
// Usage:
//   trajectory_viewer <csv_dir> [--scans <scans.bin>] [--stride n]
//                     [--point-stride n] [--map-stride n] [--line-width w]
//                     [--scan-z-span m] [--pose fused|lio] [--scan-rpy-deg r p y]
//
// <csv_dir> holds fused.csv (from offline_filter), lio.csv and gnss.csv.
// Everything is drawn in the re-centred map frame: the first GNSS fix is the
// origin, which is what offline_filter filters in.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <glk/pointcloud_buffer.hpp>
#include <glk/primitives/primitives.hpp>
#include <glk/lines.hpp>
#include <glk/thin_lines.hpp>
#include <guik/viewer/light_viewer.hpp>

namespace
{

struct Traj
{
  std::vector<double> t;
  std::vector<Eigen::Vector3f> p;
  std::vector<Eigen::Quaternionf> q;  // empty for position-only sources
};

std::vector<std::vector<double>> readCsv(const std::string & path, size_t min_cols)
{
  std::vector<std::vector<double>> rows;
  std::ifstream f(path);
  if (!f) {
    std::cerr << "cannot open " << path << '\n';
    return rows;
  }
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::vector<double> v;
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      try {v.push_back(std::stod(cell));} catch (...) {break;}
    }
    if (v.size() >= min_cols) {rows.push_back(std::move(v));}
  }
  return rows;
}

Eigen::Quaternionf fromRpy(double r, double p, double y)
{
  return Eigen::Quaternionf(
    Eigen::AngleAxisf(y, Eigen::Vector3f::UnitZ()) *
    Eigen::AngleAxisf(p, Eigen::Vector3f::UnitY()) *
    Eigen::AngleAxisf(r, Eigen::Vector3f::UnitX()));
}

// fused.csv and lio.csv: t,x,y,z,roll,pitch,yaw,...
Traj loadPoseCsv(const std::string & path)
{
  Traj tr;
  for (const auto & v : readCsv(path, 7)) {
    tr.t.push_back(v[0]);
    tr.p.emplace_back(v[1], v[2], v[3]);
    tr.q.push_back(fromRpy(v[4], v[5], v[6]));
  }
  return tr;
}

// gnss.csv: t,x,y,z,ax,ay,az,mode,pos_valid -- position only, and an invalid
// fix is not a position, so it is dropped rather than drawn as a spike.
Traj loadGnssCsv(const std::string & path)
{
  Traj tr;
  for (const auto & v : readCsv(path, 9)) {
    if (v[8] == 0.0) {continue;}
    tr.t.push_back(v[0]);
    tr.p.emplace_back(v[1], v[2], v[3]);
  }
  return tr;
}

std::vector<Eigen::Vector3f> lineVerts(const std::vector<Eigen::Vector3f> & p, int stride)
{
  std::vector<Eigen::Vector3f> s;
  if (p.size() < 2) {return s;}
  for (size_t i = 0; i < p.size(); i += std::max(1, stride)) {s.push_back(p[i]);}
  if (s.back() != p.back()) {s.push_back(p.back());}
  return s;
}

// glk::Lines, not glk::ThinLines. ThinLines passes its width to glLineWidth,
// which a core-profile GL is free to clamp to 1 -- and Mesa does, so the width
// argument silently did nothing and the routes stayed one pixel wide, invisible
// under the point cloud. glk::Lines builds actual geometry, and its width is in
// metres rather than pixels.
// No per-vertex colour array: passing one and drawing with guik::VertexColor
// rendered the routes black. The colour comes from the shader uniform instead,
// via guik::FlatColor at the call site, which is one code path fewer to be
// wrong about.
std::shared_ptr<glk::Lines> route(
  const std::vector<Eigen::Vector3f> & p, int stride, float width)
{
  return std::make_shared<glk::Lines>(width, lineVerts(p, stride), true);
}

// Scans as written by scripts/dump_scans.py --binary: a flat float32 blob with
// a small header, so the viewer needs no npz reader.
struct Scans
{
  std::vector<double> stamps;
  std::vector<std::vector<Eigen::Vector3f>> clouds;
};

Scans loadScans(const std::string & path)
{
  Scans s;
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    std::cerr << "no scans at " << path << " (trajectories only)\n";
    return s;
  }
  int64_t n = 0;
  f.read(reinterpret_cast<char *>(&n), sizeof(n));
  s.stamps.resize(n);
  std::vector<int64_t> counts(n);
  f.read(reinterpret_cast<char *>(s.stamps.data()), n * sizeof(double));
  f.read(reinterpret_cast<char *>(counts.data()), n * sizeof(int64_t));
  s.clouds.resize(n);
  for (int64_t i = 0; i < n; ++i) {
    s.clouds[i].resize(counts[i]);
    f.read(reinterpret_cast<char *>(s.clouds[i].data()), counts[i] * sizeof(Eigen::Vector3f));
  }
  std::printf("scans: %ld\n", static_cast<long>(n));
  return s;
}

// Nearest pose by time. The three streams run at different rates (LIO 10 Hz,
// GNSS 5 Hz, scans every 2 s), so every cross-stream lookup goes through this.
size_t nearest(const std::vector<double> & t, double x)
{
  if (t.empty()) {return 0;}
  const auto it = std::lower_bound(t.begin(), t.end(), x);
  if (it == t.begin()) {return 0;}
  if (it == t.end()) {return t.size() - 1;}
  const size_t i = it - t.begin();
  return (std::abs(t[i] - x) < std::abs(t[i - 1] - x)) ? i : i - 1;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: trajectory_viewer <csv_dir> [--scans f] [--stride n]\n";
    return 1;
  }
  const std::string dir = argv[1];
  std::string scan_path = dir + "/scans.bin";
  int stride = 1;
  // dump_scans.py records the Ouster sensor clock, the same clock lio.csv
  // carries before its epoch offset; zfix_to_lio.py prints the value to use.
  double scan_time_offset = 0.0;
  int point_stride = 4;    // keep 1 point in N per scan, for the live scan
  int map_stride = 4;      // and 1 in N of those again for the static map
  // Route width in METRES (glk::Lines is geometry, not glLineWidth pixels).
  float line_width = 1.5f;
  // Colour span of the live scan, metres above and below the sensor. The
  // interesting structure is the few metres either side of the vehicle.
  float scan_z_span = 6.0f;
  // Which trajectory places the scans. "lio" is the diagnostic: Leg-KILO is
  // locally consistent, so if that map is sharp the scan-to-body transform is
  // right and any smearing under "fused" is the global alignment, not framing.
  std::string pose_source = "fused";
  // Fixed rotation from the scan frame to the pose's body frame. The Ouster
  // lidar frame is not the IMU frame Leg-KILO reports in; this is the knob to
  // find that offset with, rather than guessing it in code.
  double scan_rpy[3] = {0.0, 0.0, 0.0};
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--scans") {scan_path = argv[++i];} else if (a == "--stride") {
      stride = std::atoi(argv[++i]);
    } else if (a == "--scan-time-offset") {
      scan_time_offset = std::atof(argv[++i]);
    } else if (a == "--point-stride") {
      point_stride = std::max(1, std::atoi(argv[++i]));
    } else if (a == "--map-stride") {
      map_stride = std::max(1, std::atoi(argv[++i]));
    } else if (a == "--line-width") {
      line_width = static_cast<float>(std::atof(argv[++i]));
    } else if (a == "--scan-z-span") {
      scan_z_span = static_cast<float>(std::atof(argv[++i]));
    } else if (a == "--pose") {
      pose_source = argv[++i];
    } else if (a == "--scan-rpy-deg") {
      for (int k = 0; k < 3; ++k) {scan_rpy[k] = std::atof(argv[++i]);}
    }
  }
  if (pose_source != "fused" && pose_source != "lio") {
    std::cerr << "--pose takes fused or lio\n";
    return 1;
  }

  const Traj fused = loadPoseCsv(dir + "/fused.csv");
  const Traj lio = loadPoseCsv(dir + "/lio.csv");
  const Traj gnss = loadGnssCsv(dir + "/gnss.csv");
  if (fused.p.empty()) {
    std::cerr << "no fused.csv in " << dir << '\n';
    return 1;
  }
  std::printf(
    "fused %zu  lio %zu  gnss %zu\n", fused.p.size(), lio.p.size(), gnss.p.size());

  // lio.csv is in the odom frame, which starts at its own origin. Drawing it
  // raw would put it kilometres from the others and say nothing. Anchoring it
  // at the first fused pose shows what the LIO does on its own *from the same
  // start*, which is the comparison worth seeing: the two curves separate by
  // exactly the drift the filter is correcting.
  Traj lio_anchored = lio;
  if (!lio.p.empty()) {
    const Eigen::Vector3f shift = fused.p.front() - lio.p.front();
    for (auto & p : lio_anchored.p) {p += shift;}
  }

  Scans scans = loadScans(scan_path);
  for (auto & s : scans.stamps) {s += scan_time_offset;}

  // Snapping scans to poses on a different clock would place every one of them
  // at whichever end of the trajectory is nearest, and quietly draw a heap
  // rather than a map. Say so instead.
  if (!scans.stamps.empty()) {
    const double lo = fused.t.front() - 60.0;
    const double hi = fused.t.back() + 60.0;
    const bool overlaps =
      scans.stamps.back() >= lo && scans.stamps.front() <= hi;
    if (!overlaps) {
      std::fprintf(
        stderr,
        "scan stamps [%.3f .. %.3f] do not overlap the trajectory [%.3f .. %.3f].\n"
        "Pass --scan-time-offset %.6f (the value zfix_to_lio.py printed).\n",
        scans.stamps.front(), scans.stamps.back(), fused.t.front(), fused.t.back(),
        fused.t.front() - scans.stamps.front());
      return 1;
    }
  }

  auto viewer = guik::LightViewer::instance();
  viewer->set_clear_color(Eigen::Vector4f(0.08f, 0.09f, 0.11f, 1.0f));
  viewer->enable_vsync();

  // Green, blue and magenta rather than green/amber/red: the three have to be
  // told apart instantly against a white map, and the warm three did not
  // separate. line_width is what makes them readable at route scale at all --
  // a one-pixel line disappears under the point cloud.
  viewer->update_drawable(
    "fused", route(fused.p, stride, line_width),
    guik::FlatColor(0.10f, 1.00f, 0.35f, 1.0f));
  viewer->update_drawable(
    "gnss", route(gnss.p, stride, line_width),
    guik::FlatColor(0.20f, 0.70f, 1.00f, 1.0f));
  viewer->update_drawable(
    "lio", route(lio_anchored.p, stride, line_width),
    guik::FlatColor(1.00f, 0.15f, 0.85f, 1.0f));

  // Scans are in the LiDAR body frame; the fused pose of the same instant puts
  // them in the map. This is the "snap" -- the map is only as consistent as the
  // trajectory that placed it.
  //
  // Each scan is transformed once, here, and kept as its own block. The naive
  // version rebuilt one buffer of every point seen so far on every frame, which
  // at 12 M points is several hundred MB of upload per frame and stalls the
  // viewer; only the visible window is uploaded now, and only when it changes.
  struct Placed
  {
    double t{0.0};
    std::vector<Eigen::Vector3f> points;
    // Height of each point in the sensor frame, i.e. relative to the vehicle at
    // that instant. The live scan is coloured by this rather than by map z:
    // absolute height changes by over 100 m along this route and would swamp
    // the few metres of structure that say whether a scan sits where it should.
    std::vector<float> local_z;
  };
  const Traj & placing = (pose_source == "lio") ? lio_anchored : fused;
  const Eigen::Matrix3f S =
    fromRpy(
    scan_rpy[0] * M_PI / 180.0, scan_rpy[1] * M_PI / 180.0,
    scan_rpy[2] * M_PI / 180.0).toRotationMatrix();
  std::printf(
    "placing scans with the %s trajectory, scan rpy [%.1f %.1f %.1f] deg\n",
    pose_source.c_str(), scan_rpy[0], scan_rpy[1], scan_rpy[2]);

  std::vector<Placed> placed;
  std::vector<Eigen::Vector3f> map_points;   // the finished map, drawn white
  size_t total_points = 0;
  for (size_t i = 0; i < scans.clouds.size(); ++i) {
    const size_t k = nearest(placing.t, scans.stamps[i]);
    if (std::abs(placing.t[k] - scans.stamps[i]) > 0.2) {continue;}
    const Eigen::Matrix3f R = placing.q[k].toRotationMatrix() * S;
    const Eigen::Vector3f tr = placing.p[k];
    Placed pl;
    pl.t = scans.stamps[i];
    pl.points.reserve(scans.clouds[i].size() / point_stride + 1);
    pl.local_z.reserve(scans.clouds[i].size() / point_stride + 1);
    for (size_t j = 0; j < scans.clouds[i].size(); j += point_stride) {
      const Eigen::Vector3f & b = scans.clouds[i][j];
      pl.points.push_back(R * b + tr);
      pl.local_z.push_back((S * b).z());
    }
    total_points += pl.points.size();
    for (size_t j = 0; j < pl.points.size(); j += map_stride) {
      map_points.push_back(pl.points[j]);
    }
    placed.push_back(std::move(pl));
  }
  std::printf(
    "placed %zu scans, %zu points after 1/%d decimation; map %zu points\n",
    placed.size(), total_points, point_stride, map_points.size());

  // The finished map, static and white: the backdrop the live scan is read
  // against. Uploading it once means the per-frame cost is one scan, not the
  // whole run.
  if (!map_points.empty()) {
    viewer->update_drawable(
      "map", std::make_shared<glk::PointCloudBuffer>(map_points),
      guik::FlatColor(0.85f, 0.87f, 0.90f, 1.0f).set_point_scale(1.0f));
  }

  const double t0 = fused.t.front();
  const double t1 = fused.t.back();
  const double duration = t1 - t0;

  float cursor = 0.0f;
  float speed = 60.0f;          // bag seconds per wall second
  bool playing = true, show_map = true, show_scan = true, follow = true;
  bool map_shown = !map_points.empty();
  size_t last_scan = std::numeric_limits<size_t>::max();
  double last_frame = ImGui::GetTime();

  viewer->register_ui_callback("controls", [&]() {
      auto & v = *guik::LightViewer::instance();

      const double now = ImGui::GetTime();
      const double wall_dt = std::min(0.1, now - last_frame);
      last_frame = now;
      if (playing) {
        cursor += static_cast<float>(wall_dt * speed);
        if (cursor >= duration) {cursor = 0.0f;}   // loop
      }

      ImGui::Text("run %.0f s   |   t = %.0f s", duration, cursor);
      ImGui::TextColored(ImVec4(0.10f, 1.00f, 0.35f, 1.0f), "== fused");
      ImGui::SameLine();
      ImGui::TextColored(ImVec4(0.20f, 0.70f, 1.00f, 1.0f), "== GNSS only");
      ImGui::SameLine();
      ImGui::TextColored(ImVec4(1.00f, 0.15f, 0.85f, 1.0f), "== LIO only");
      ImGui::TextColored(ImVec4(0.85f, 0.87f, 0.90f, 1.0f), "map (white)");
      ImGui::SameLine();
      ImGui::Text("| live scan coloured by height above the sensor");
      ImGui::Separator();

      if (ImGui::Button(playing ? "pause" : "play")) {playing = !playing;}
      ImGui::SameLine();
      if (ImGui::Button("restart")) {cursor = 0.0f;}
      ImGui::SameLine();
      ImGui::SetNextItemWidth(160);
      ImGui::SliderFloat("x speed", &speed, 1.0f, 400.0f, "%.0f");
      ImGui::SetNextItemWidth(260);
      ImGui::SliderFloat("t [s]", &cursor, 0.0f, static_cast<float>(duration));
      ImGui::Checkbox("map", &show_map);
      ImGui::SameLine();
      ImGui::Checkbox("live scan", &show_scan);
      ImGui::SameLine();
      ImGui::Checkbox("follow", &follow);

      const double t = t0 + cursor;
      const size_t fi = nearest(fused.t, t);
      const size_t gi = nearest(gnss.t, t);
      const size_t li = nearest(lio_anchored.t, t);

      if (!gnss.p.empty()) {
        ImGui::Text(
          "fused - GNSS  dz %+.2f m  d3 %.2f m",
          fused.p[fi].z() - gnss.p[gi].z(), (fused.p[fi] - gnss.p[gi]).norm());
      }
      if (!lio_anchored.p.empty() && !gnss.p.empty()) {
        ImGui::Text(
          "LIO   - GNSS  dz %+.2f m  d3 %.2f m",
          lio_anchored.p[li].z() - gnss.p[gi].z(),
          (lio_anchored.p[li] - gnss.p[gi]).norm());
      }

      // Heading error against GNSS course over ground. In position-only mode
      // yaw is only weakly observable, so this is the number that says whether
      // the scans can line up at all -- a wrong yaw rotates every scan about
      // the vehicle and smears the map however good the position looks.
      if (gnss.p.size() > 2 && gi + 1 < gnss.p.size()) {
        const Eigen::Vector3f d = gnss.p[gi + 1] - gnss.p[gi];
        if (d.head<2>().norm() > 0.2f) {
          const double cog = std::atan2(d.y(), d.x());
          const Eigen::Vector3f fwd = fused.q[fi] * Eigen::Vector3f::UnitX();
          const double fy = std::atan2(fwd.y(), fwd.x());
          double e = fy - cog;
          while (e > M_PI) {e -= 2 * M_PI;}
          while (e < -M_PI) {e += 2 * M_PI;}
          ImGui::Text("fused yaw - GNSS course  %+.1f deg", e * 180.0 / M_PI);
        }
      }

      if (show_map && !map_points.empty()) {
        if (!map_shown) {
          v.update_drawable(
            "map", std::make_shared<glk::PointCloudBuffer>(map_points),
            guik::FlatColor(0.85f, 0.87f, 0.90f, 1.0f).set_point_scale(1.0f));
          map_shown = true;
        }
      } else if (map_shown) {
        v.remove_drawable("map");
        map_shown = false;
      }

      // The live scan: the one scan at the cursor, coloured by its height in
      // the sensor frame. Only re-uploaded when the cursor crosses into a new
      // scan, so playback costs one small buffer per scan rather than per frame.
      size_t hi = 0;
      while (hi < placed.size() && placed[hi].t <= t) {++hi;}
      const size_t cur = (hi == 0) ? 0 : hi - 1;

      if (!show_scan || placed.empty()) {
        v.remove_drawable("scan");
        last_scan = std::numeric_limits<size_t>::max();
      } else if (cur != last_scan) {
        const Placed & pl = placed[cur];
        auto buf = std::make_shared<glk::PointCloudBuffer>(pl.points);
        buf->add_intensity(glk::COLORMAP::TURBO, pl.local_z, 1.0f / scan_z_span);
        v.update_drawable("scan", buf, guik::VertexColor().set_point_scale(3.0f));
        last_scan = cur;
      }

      v.update_drawable(
        "vehicle", glk::Primitives::coordinate_system(),
        guik::VertexColor(
          Eigen::Translation3f(fused.p[fi]) * fused.q[fi] *
          Eigen::UniformScaling<float>(8.0f)));
      if (follow) {v.lookat(fused.p[fi]);}
    });

  viewer->spin();
  return 0;
}
