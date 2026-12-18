// ROS 2 wrapper around Se3Filter.
//
// Subscribes  : LIO odometry (/lio/odometry, odom -> base_link); from the
//               Ellipse-D driver the INS solution (/sbg/ekf_nav + /sbg/ekf_quat),
//               the raw GNSS fix (/sbg/gps_pos) and velocity (/sbg/gps_vel) as
//               fallback, and /sbg/status for health
// Publishes   : /localization/odometry_global (pose + twist, both with
//               covariance), /localization/fusion_nis, /diagnostics,
//               /localization/health (av_msgs/LocalizationHealth, 20 Hz, only
//               when built with av_msgs),
//               TF map -> odom
// Side effects: CSV logs in the offline_filter formats, so any live run can be
//               replayed through offline_filter.
//
// Measurement priority, per LIO step: INS pose when the Ellipse-D reports a full
// solution, else the raw fix. Heading: INS heading when valid (works at a
// standstill with a multi-antenna receiver), else GNSS course while moving.
//
// Map frame: a conformal projection (map_projection: tm | utm) about
// map_origin_lla, the first fix when unset. Every position enters through
// latitude/longitude, and every true-north heading is rotated by the grid
// convergence at its own position. The driver's /imu/odometry (/sbg/odometry)
// is deliberately not used: its position is UTM, in the zone of whatever fix the
// driver saw first and relative to that fix -- a new origin on every restart --
// in grid axes that differ from its true-north attitude by the convergence.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <limits>
#include <ios>
#include <memory>
#include <string>
#include <vector>

#include <GeographicLib/TransverseMercator.hpp>
#include <GeographicLib/UTMUPS.hpp>
#include <rclcpp/rclcpp.hpp>
#ifdef SE3_HAVE_AV_MSGS
#include <av_msgs/msg/localization_health.hpp>
#endif
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sbg_driver/msg/sbg_ekf_nav.hpp>
#include <sbg_driver/msg/sbg_ekf_quat.hpp>
#include <sbg_driver/msg/sbg_gps_pos.hpp>
#include <sbg_driver/msg/sbg_gps_vel.hpp>
#include <sbg_driver/msg/sbg_status.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "se3_global_fusion/fusion_core.hpp"
#include "se3_global_fusion/lio_guard.hpp"
#include "se3_global_fusion/output_guard.hpp"
#include "se3_global_fusion/input_health.hpp"
#include "se3_global_fusion/core_trace.hpp"

namespace se3_global_fusion
{
namespace
{

constexpr double kD2r = M_PI / 180.0;

#ifdef SE3_HAVE_AV_MSGS
// av_msgs/LocalizationHealth reason code for a health message. First match
// wins, so the messages that only mention LIO sit before "LIO".
uint16_t reasonCode(const std::string & why)
{
  using LH = av_msgs::msg::LocalizationHealth;
  static const std::vector<std::pair<const char *, uint16_t>> table = {
    {"not initialized", LH::REASON_INITIALISING},
    {"no global fix yet", LH::REASON_INITIALISING},
    {"no position fix", LH::REASON_GNSS_STALE},
    {"position uncertainty", LH::REASON_COVARIANCE_LIMIT},
    {"LIO stale", LH::REASON_INPUT_STALE},
    {"LIO gap", LH::REASON_INPUT_STALE},
    {"LIO", LH::REASON_LIO_NOT_CONVERGED},  // velocity check, invalid / reset LIO
    {"GNSS stale", LH::REASON_GNSS_STALE},
    {"unavailable", LH::REASON_INPUT_STALE},  // INS heading / pose
    {"out-of-order", LH::REASON_INPUT_STALE},
    {"INS", LH::REASON_GNSS_UNUSABLE},  // invalid INS position / quaternion
    {"Ellipse-D", LH::REASON_GNSS_UNUSABLE},
    {"position innovation", LH::REASON_GNSS_UNUSABLE},
    {"transform", LH::REASON_TF_INCOMPLETE},
  };
  for (const auto & [key, code] : table) {
    if (why.find(key) != std::string::npos) {return code;}
  }
  return LH::REASON_NONE;  // "alignment converging", "fused"
}
#endif  // SE3_HAVE_AV_MSGS

manif::SE3d fromMsg(const geometry_msgs::msg::Pose & p)
{
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  q.normalize();
  return manif::SE3d(Eigen::Vector3d(p.position.x, p.position.y, p.position.z), q);
}

void toMsg(const manif::SE3d & T, geometry_msgs::msg::Pose & p)
{
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  const Eigen::Quaterniond q = T.quat();
  p.orientation.w = q.w();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
}

// Standard aerospace roll-pitch-yaw. Eigen's eulerAngles(2,1,0) is NOT usable
// here: it constrains the middle angle to [0, pi] and happily reports a level
// vehicle as roll=pi, pitch=pi, yaw=pi.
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

// Latitude/longitude -> map metres, and the grid convergence there.
//
// Conformal, because the LIO measures true local shapes: a projection that
// distorts angles or scale shows up as GNSS disagreeing with the LIO. The flat
// lat/lon approximation this replaces had an east-scale error of
// tan(lat) * dlat -- 0.6 % (6 m/km) 100 km north of the origin at 20 N, fine on
// a 29 km bag and useless over a race stage. A true tangent plane tilts its up
// axis 0.9 deg per 100 km, against a gravity-aligned LIO.
//
//   tm : transverse Mercator, central meridian through the origin, k0 = 1.
//        Scale error ~ x^2 / 2R^2: 0.01 % at 100 km east-west, 0.11 % at 300.
//        No zones, so no jumps; one origin per race stage.
//   utm: UTM in the origin's zone (or utm_zone), coordinates relative to the
//        origin. Scale within 0.04 % inside the zone; leaving it distorts.
//
// z is altitude minus the origin's. gamma is the bearing of grid north
// clockwise from true north, so a true ENU yaw becomes yaw + gamma in the map.
class MapProjection
{
public:
  void configure(const std::string & kind, int utm_zone)
  {
    utm_ = kind == "utm";
    if (!utm_ && kind != "tm") {throw std::invalid_argument("map_projection must be tm or utm");}
    zone_ = utm_zone;
  }

  bool ready() const { return ready_; }
  bool utm() const { return utm_; }
  int zone() const { return zone_; }
  double lat0() const { return lat0_; }
  double lon0() const { return lon0_; }
  double alt0() const { return alt0_; }

  void setOrigin(double lat, double lon, double alt)
  {
    lat0_ = lat;
    lon0_ = lon;
    alt0_ = alt;
    if (utm_ && zone_ <= 0) {zone_ = GeographicLib::UTMUPS::StandardZone(lat, lon);}
    double g, k;
    raw(lat, lon, x0_, y0_, g, k);
    ready_ = true;
  }

  // Map position and convergence (radians) of a fix.
  Eigen::Vector3d forward(double lat, double lon, double alt, double & gamma) const
  {
    double x, y, g, k;
    raw(lat, lon, x, y, g, k);
    gamma = g * kD2r;
    return {x - x0_, y - y0_, alt - alt0_};
  }

private:
  void raw(double lat, double lon, double & x, double & y, double & g, double & k) const
  {
    if (utm_) {
      int zone;
      bool north;
      GeographicLib::UTMUPS::Forward(lat, lon, zone, north, x, y, g, k, zone_);
    } else {
      static const GeographicLib::TransverseMercator tm(
        GeographicLib::Constants::WGS84_a(), GeographicLib::Constants::WGS84_f(), 1.0);
      tm.Forward(lon0_, lat, lon, x, y, g, k);
    }
  }

  bool utm_{false}, ready_{false};
  int zone_{0};
  double lat0_{0.0}, lon0_{0.0}, alt0_{0.0}, x0_{0.0}, y0_{0.0};
};

// q_ned_frd (FRD body in NED) -> q_enu_flu (FLU body in ENU).
Eigen::Quaterniond nedFrdToEnuFlu(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d ned_to_enu;
  ned_to_enu << 0, 1, 0, 1, 0, 0, 0, 0, -1;
  const Eigen::Matrix3d frd_to_flu = Eigen::Vector3d(1, -1, -1).asDiagonal();
  return Eigen::Quaterniond(ned_to_enu * q.toRotationMatrix() * frd_to_flu).normalized();
}

// Rotation about map z by the grid convergence: true-north attitude -> map.
Eigen::Quaterniond toGrid(const Eigen::Quaterniond & q, double gamma)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(gamma, Eigen::Vector3d::UnitZ())) * q;
}

Matrix6d diagFromStd(const std::vector<double> & pos_std, const std::vector<double> & rot_std_deg)
{
  Vector6d v;
  for (int i = 0; i < 3; ++i) {
    v(i) = pos_std.at(i) * pos_std.at(i);
    v(i + 3) = std::pow(rot_std_deg.at(i) * kD2r, 2);
  }
  return v.asDiagonal();
}

}  // namespace

class FusionNode : public rclcpp::Node
{
public:
  FusionNode()
  : Node("se3_global_fusion")
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    // Until the first global fix initializes the filter, publish the LIO pose
    // with map = odom (identity) instead of nothing, so ego-motion consumers
    // never go silent. map becomes georeferenced at the first fix, in one
    // step (diagnostics: map_georeferenced).
    publish_before_fix_ = declare_parameter<bool>("publish_before_fix", false);
    // Leg-KILO stamps its odometry with the Ouster sensor clock unless the
    // sensor is time-synchronised; this moves it onto the GNSS timeline
    // (scripts/estimate_time_offset.py). 0 on a PTP-synced vehicle.
    // offline_filter mirrors this as --lio-time-offset (not --lio-latency).
    lio_time_offset_ = declare_parameter<double>("lio_time_offset_s", 0.0);

    // The map is projected about this point. Fix it per stage on the vehicle:
    // an origin taken from the first fix moves every run and every map built
    // on it.
    projection_.configure(
      declare_parameter<std::string>("map_projection", "tm"),
      declare_parameter<int>("utm_zone", 0));
    const auto origin =
      declare_parameter<std::vector<double>>("map_origin_lla", std::vector<double>{0.0});
    if (origin.size() == 3) {projection_.setOrigin(origin[0], origin[1], origin[2]);}

    use_gnss_ = declare_parameter<bool>("use_gnss_position", true);
    r_gnss_scale_ = declare_parameter<double>("gnss_r_scale", 1.0);
    r_gnss_floor_ = declare_parameter<double>("gnss_r_std_min", 0.1);

    use_course_ = declare_parameter<bool>("use_course_heading", true);
    heading_min_speed_ = declare_parameter<double>("heading_min_speed", 5.0);
    heading_sd_min_ = declare_parameter<double>("heading_std_min_deg", 5.0) * kD2r;
    heading_max_dt_ = declare_parameter<double>("heading_max_dt_s", 0.15);
    heading_offset_ = declare_parameter<double>("heading_offset_deg", 0.0) * kD2r;
    core_.filter.setNisThresholdYaw(declare_parameter<double>("nis_threshold_yaw", 6.63));
    core_.filter.setMaxHeadingResidual(
      declare_parameter<double>("heading_max_residual_deg", 30.0) * kD2r);

    // Full INS pose instead of raw GNSS, only while the Ellipse-D reports a
    // complete solution. Needs a calibrated extrinsic (below).
    use_ins_ = declare_parameter<bool>("use_ins_pose", false);
    ins_min_mode_ = declare_parameter<int>("ins_min_solution_mode", 4);  // NAV_POSITION
    // INS heading alone, whenever the Ellipse-D flags it valid -- with a
    // multi-antenna receiver that is from power-on, standing still.
    use_ins_heading_ = declare_parameter<bool>("use_ins_heading", false);
    ins_heading_sd_min_ = declare_parameter<double>("ins_heading_std_min_deg", 0.5) * kD2r;
    // The SBG driver with use_enu:false publishes NED/FRD quaternions and
    // NED velocities; the filter works in ENU/FLU.
    sbg_ned_ = declare_parameter<bool>("sbg_ned", false);

    core_.filter.setNisThreshold(declare_parameter<double>("nis_threshold_6dof", 16.81));
    core_.filter.setNisThresholdPosition(declare_parameter<double>("nis_threshold_3dof", 11.34));
    core_.filter.setProcessNoise(
      diagFromStd(
        declare_parameter<std::vector<double>>("q_position_std", {0.05, 0.05, 0.05}),
        declare_parameter<std::vector<double>>("q_rotation_std_deg", {0.10, 0.10, 0.50})));
    core_.filter.setDistanceProcessNoise(
      diagFromStd(
        declare_parameter<std::vector<double>>("qd_position_std", {0.0, 0.0, 0.0}),
        declare_parameter<std::vector<double>>("qd_rotation_std_deg", {0.0, 0.0, 0.0})));
    // Floor on the INS covariance so an over-confident driver cannot make the
    // filter chase high-frequency noise.
    r_floor_ = diagFromStd(
      declare_parameter<std::vector<double>>("r_position_std_min", {0.05, 0.05, 0.10}),
      declare_parameter<std::vector<double>>("r_rotation_std_deg_min", {0.2, 0.2, 0.3}));

    lio_guard_.jump_m = declare_parameter<double>("lio_reset_jump_m", 0.0);
    lio_future_tolerance_ = declare_parameter<double>("lio_future_tolerance_s", 0.0);
    output_guard_.speed = declare_parameter<double>("output_correction_speed_mps", 0.0);
    output_guard_.acceleration = declare_parameter<double>("output_correction_accel_mps2", 0.0);
    output_guard_.validate();
    recovery_.enabled = output_guard_.enabled();
    recovery_.offset_m = declare_parameter<double>("output_reanchor_offset_m", 0.0);
    recovery_.confirm_s = declare_parameter<double>("output_reanchor_confirm_s", 5.0);
    recovery_.max_std_m = declare_parameter<double>("output_reanchor_max_std_m", 1.0);
    recovery_.validate();
    health_fix_timeout_ = declare_parameter<double>("health_fix_timeout_s", 5.0);
    health_lio_timeout_ = declare_parameter<double>("health_lio_timeout_s", 1.0);
    health_warn_sd_ = declare_parameter<double>("health_warn_std_m", 1.5);
    // LIO forward speed can drift on feature-poor roads. Compare it with the
    // INS (ekf_nav, or gps_vel below ins_min_solution_mode) and report it.
    speed_check_min_speed_ = declare_parameter<double>("speed_check_min_speed_mps", 2.0);
    speed_check_tau_ = declare_parameter<double>("speed_check_tau_s", 1.0);
    speed_diff_warn_ = declare_parameter<double>("speed_diff_warn_mps", 0.5);
    speed_diff_error_ = declare_parameter<double>("speed_diff_error_mps", 1.5);
    speed_ratio_warn_ = declare_parameter<double>("speed_ratio_warn", 0.05);
    speed_ratio_error_ = declare_parameter<double>("speed_ratio_error", 0.15);
    // LIO's vertical velocity against the INS's, in base_link (vertical drift).
    vz_diff_warn_ = declare_parameter<double>("vz_diff_warn_mps", 0.3);
    vz_diff_error_ = declare_parameter<double>("vz_diff_error_mps", 1.0);
    speed_error_hold_ = declare_parameter<double>("speed_error_hold_s", 2.0);
    ins_velocity_max_age_ = declare_parameter<double>("ins_velocity_max_age_s", 0.2);
    // Once georeferenced, publish the INS velocity (moved to base_link) as the
    // output's linear twist instead of the LIO's; angular twist stays LIO's.
    twist_from_ins_ = declare_parameter<bool>("output_twist_from_ins", false);
    health_error_sd_ = declare_parameter<double>("health_error_std_m", 5.0);

    // E = T_liobody_sbgbody. Identity until calibrated (estimate_extrinsic.py).
    {
      const auto xyz = declare_parameter<std::vector<double>>("extrinsic_xyz", {0.0, 0.0, 0.0});
      const auto rpy =
        declare_parameter<std::vector<double>>("extrinsic_rpy_deg", {0.0, 0.0, 0.0});
      const Eigen::Quaterniond q =
        Eigen::AngleAxisd(rpy.at(2) * kD2r, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(rpy.at(1) * kD2r, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(rpy.at(0) * kD2r, Eigen::Vector3d::UnitX());
      extrinsic_ = manif::SE3d(Eigen::Vector3d(xyz.at(0), xyz.at(1), xyz.at(2)), q);
      core_.filter.setExtrinsic(extrinsic_);
    }

    core_.cfg.use_ins_pose = use_ins_;
    core_.cfg.use_gnss = use_gnss_;
    core_.cfg.use_course = use_course_;
    core_.cfg.use_ins_heading = use_ins_heading_;
    core_.cfg.heading_min_speed = heading_min_speed_;
    core_.cfg.heading_sd_min = heading_sd_min_;
    core_.cfg.ins_heading_sd_min = ins_heading_sd_min_;
    core_.cfg.heading_max_dt = heading_max_dt_;
    core_.cfg.heading_offset = heading_offset_;
    core_.cfg.course_velocity_sd = declare_parameter<double>("course_velocity_std", 0.0);
    core_.cfg.course_accel_sd = declare_parameter<double>("course_accel_std_deg", 0.0) * kD2r;
    core_.filter.setIekfIterations(declare_parameter<int>("iekf_iterations", 1));
    core_.filter.setAdaptiveRAlpha(declare_parameter<double>("adaptive_r_alpha", 0.0));
    core_.filter.setRobustK(declare_parameter<double>("robust_k", 0.0));
    core_.filter.setInsBiasStd(declare_parameter<double>("ins_bias_std", 0.0));
    output_blend_s_ = declare_parameter<double>("output_blend_s", 0.0);
    core_.filter.setOutputBlendDuration(output_blend_s_);
    core_.cfg.gnss_z_r_scale = declare_parameter<double>("gnss_z_r_scale", 1.0);
    core_.cfg.defer_position_seed = declare_parameter<bool>("defer_position_seed", false);
    core_.cfg.reinit_after = declare_parameter<int>("reinit_after_rejections", 5);
    core_.on_update = [this](double t, const UpdateResult & r) {
        if (!r.accepted || r.nis > 16.81) fault("position innovation / gated update", 1);
        std_msgs::msg::Float64 nis;
        nis.data = r.nis;
        pub_nis_->publish(nis);
        if (nis_csv_.is_open()) {
          nis_csv_ << t << ',' << r.nis << ',' << (r.accepted ? 1 : 0);
          for (int i = 0; i < 6; ++i) {nis_csv_ << ',' << r.residual(i);}
          nis_csv_ << '\n';
        }
      };
    if (recovery_.offset_m > 0) {
      core_.on_gnss_gate = [this](const Fix & f, const manif::SE3d & L, const UpdateResult & r) {
        recovery_fix_ = f; recovery_lio_ = L;
        const double now = std::max(get_clock()->now().seconds(), recovery_time_);
        recovery_.observe(now, f.t, f.recovery_valid, r.accepted, r.nis, f.sd, f.p,
          (L * extrinsic_).translation(), core_.filter.alignment().rotation());
      };
    }
    core_.on_seed = [this](double t) {RCLCPP_INFO(get_logger(), "filter initialized at t=%.3f", t);};
    core_.on_reanchor = [this](double) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "re-anchored after %d rejections (%ld total)",
          core_.cfg.reinit_after, core_.reanchors);
      };

    const auto csv_dir = declare_parameter<std::string>("csv_dir", "");
    if (!csv_dir.empty()) {openCsv(csv_dir);}

    auto qos = rclcpp::SensorDataQoS().keep_last(200);
    sub_lio_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter<std::string>("lio_topic", "/lio/odometry"), qos,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {onLio(*m);});
    if (use_gnss_) {
      sub_fix_ = create_subscription<sbg_driver::msg::SbgGpsPos>(
        declare_parameter<std::string>("gnss_topic", "/sbg/gps_pos"), qos,
        [this](sbg_driver::msg::SbgGpsPos::ConstSharedPtr m) {onFix(*m);});
    }
    if (use_course_) {
      sub_vel_ = create_subscription<sbg_driver::msg::SbgGpsVel>(
        declare_parameter<std::string>("gnss_velocity_topic", "/sbg/gps_vel"), qos,
        [this](sbg_driver::msg::SbgGpsVel::ConstSharedPtr m) {onVel(*m);});
    }
    if (use_ins_ || use_ins_heading_) {
      sub_nav_ = create_subscription<sbg_driver::msg::SbgEkfNav>(
        declare_parameter<std::string>("ins_nav_topic", "/sbg/ekf_nav"), qos,
        [this](sbg_driver::msg::SbgEkfNav::ConstSharedPtr m) {onNav(*m);});
      sub_quat_ = create_subscription<sbg_driver::msg::SbgEkfQuat>(
        declare_parameter<std::string>("ins_quat_topic", "/sbg/ekf_quat"),
        rclcpp::SensorDataQoS().keep_last(1000),
        [this](sbg_driver::msg::SbgEkfQuat::ConstSharedPtr m) {onQuat(*m);});
    }
    sub_status_ = create_subscription<sbg_driver::msg::SbgStatus>(
      declare_parameter<std::string>("sbg_status_topic", "/sbg/status"), qos,
      [this](sbg_driver::msg::SbgStatus::ConstSharedPtr m) {sbg_status_ = *m; have_status_ = true;});

    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(
      declare_parameter<std::string>("output_topic", "/localization/odometry_global"), 10);
    pub_nis_ = create_publisher<std_msgs::msg::Float64>("/localization/fusion_nis", 10);
    pub_diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
#ifdef SE3_HAVE_AV_MSGS
    // av_msgs/LocalizationHealth for the supervisor and the HMI. Best-effort
    // like the supervisor's subscription, and faster than its 0.2 s staleness
    // timeout; /diagnostics stays at 1 Hz.
    pub_loc_health_ = create_publisher<av_msgs::msg::LocalizationHealth>(
      declare_parameter<std::string>("localization_health_topic", "/localization/health"),
      rclcpp::QoS(1).best_effort());
#endif
    // Only to report tf_ready: whether map -> base_frame resolves end to end.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this);
    // On the node clock, so a replay at any rate reports ages in data time.
    health_timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::seconds(1), [this] {publishHealth();});
    const double loc_health_hz = declare_parameter<double>("localization_health_rate_hz", 20.0);
    if (loc_health_hz > 0.0) {
      loc_health_timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(1.0 / loc_health_hz),
        [this] {publishHealth(false);});
    }
    if (use_ins_ || use_ins_heading_) {
      ins_health_timer_ = rclcpp::create_timer(
        this, get_clock(), std::chrono::milliseconds(InputHealth::ins_poll_ms), [this] {
          if (inputHealth().insChanged(get_clock()->now().seconds(), ins_unavailable_))
            publishHealth();
        });
    }

    RCLCPP_INFO(
      get_logger(), "se3_global_fusion up: ins_pose=%d ins_heading=%d gnss=%d course=%d, map origin %s",
      use_ins_, use_ins_heading_, use_gnss_, use_course_,
      projection_.ready() ? "fixed" : "from first fix");
  }

private:
  void openCsv(const std::string & dir)
  {
    core_trace_.open(dir + "/core_trace.csv");
    std::ofstream args(dir + "/core_trace.args");
    if (!args) throw std::runtime_error("cannot open core trace configuration");
    args << std::setprecision(17) << "core_trace_config_v2\n" << SE3_REPLAY_BUILD_ID << "\n";
    for (const auto & mapping : std::vector<std::pair<std::string, std::string>>{
      {"q_position_std", "--q-pos"}, {"q_rotation_std_deg", "--q-rot-deg"},
      {"qd_position_std", "--qd-pos"}, {"qd_rotation_std_deg", "--qd-rot-deg"},
      {"extrinsic_xyz", "--extrinsic-xyz"}, {"extrinsic_rpy_deg", "--extrinsic-rpy-deg"}}) {
      args << mapping.second;
      // as_double_array() borrows storage from Parameter. Keep its owner alive
      // through the loop (a range-for does not extend this temporary in C++17).
      const auto parameter = get_parameter(mapping.first);
      for (double v : parameter.as_double_array()) args << ' ' << v;
      args << '\n';
    }
    for (const auto & mapping : std::vector<std::pair<std::string, std::string>>{
      {"nis_threshold_6dof", "--nis-pose"}, {"nis_threshold_3dof", "--nis-pos"},
      {"nis_threshold_yaw", "--nis-yaw"}, {"heading_max_residual_deg", "--heading-max-resid-deg"},
      {"heading_min_speed", "--heading-min-speed"}, {"heading_std_min_deg", "--heading-std-deg"},
      {"ins_heading_std_min_deg", "--ins-heading-std-deg"},
      {"heading_max_dt_s", "--heading-max-dt"}, {"heading_offset_deg", "--heading-offset-deg"},
      {"course_velocity_std", "--course-velocity-std"}, {"course_accel_std_deg", "--course-accel-std-deg"},
      {"gnss_z_r_scale", "--gnss-z-r-scale"}, {"ins_bias_std", "--ins-bias-std"},
      {"robust_k", "--robust-k"}, {"adaptive_r_alpha", "--adaptive-r-alpha"},
      {"output_blend_s", "--output-blend-s"}})
      args << mapping.second << ' ' << get_parameter(mapping.first).as_double() << '\n';
    args << "--iekf-iterations " << get_parameter("iekf_iterations").as_int() << '\n'
         << "--reinit-after " << core_.cfg.reinit_after << '\n';
    if (!core_.cfg.use_course) args << "--no-heading\n";
    if (!core_.cfg.use_gnss) args << "--no-gnss\n";
    if (core_.cfg.use_ins_pose) args << "--use-ins-pose\n";
    if (core_.cfg.use_ins_heading) args << "--use-ins-heading\n";
    if (core_.cfg.defer_position_seed) args << "--defer-position-seed\n";
    args << "--reanchor-offset " << recovery_.offset_m << "\nend\n";
    args.flush();
    if (!args) throw std::runtime_error("core trace configuration write failed");
    lio_csv_.open(dir + "/lio.csv");
    gnss_csv_.open(dir + "/gnss.csv");
    vel_csv_.open(dir + "/gpsvel.csv");
    fused_csv_.open(dir + "/fused.csv");
    nis_csv_.open(dir + "/nis.csv");
    recovery_csv_.open(dir + "/recovery.csv");
    // Default precision would render an epoch stamp as 1.78666e+09.
    for (auto * f : {&lio_csv_, &gnss_csv_, &vel_csv_, &fused_csv_, &nis_csv_, &recovery_csv_}) {
      f->setf(std::ios::fixed);
      f->precision(9);
    }
    // Quaternion rounding at a distant odom origin otherwise dominates the
    // 1e-6 TF closure gate. Preserve doubles in the synchronized evidence.
    recovery_csv_.precision(17);
    lio_csv_ << "t,x,y,z,roll,pitch,yaw\n";
    gnss_csv_ << "t,x,y,z,ax,ay,az,mode,pos_valid\n";
    vel_csv_ << "t,speed,course_enu,course_std\n";
    fused_csv_ << "t,x,y,z,roll,pitch,yaw,sx,sy,sz,sroll,spitch,syaw,"
               << "mo_x,mo_y,mo_z,mo_roll,mo_pitch,mo_yaw\n";
    nis_csv_ << "t,nis,accepted,rx,ry,rz,rrx,rry,rrz\n";
    recovery_csv_ << "t,stamp";
    for (const char * name : {"lio", "raw_lio", "alignment", "internal", "published", "tf"})
      for (const char * axis : {"x", "y", "z", "qw", "qx", "qy", "qz"})
        recovery_csv_ << ',' << name << '_' << axis;
    recovery_csv_ << ",bias_x,bias_y,bias_z";
    for (int i = 0; i < 9; ++i)
      for (int j = 0; j < 9; ++j) recovery_csv_ << ",p" << i << j;
    recovery_csv_ << ",lag_x,lag_y,lag_z,lag_norm_m,mode,expected_settle_s,qualification_s,"
      "reanchor_count,reanchor_stamp,reanchor_jump_m,reanchor_reason\n";
  }

  // t,x,y,z,roll,pitch,yaw without the line end.
  static void poseFields(std::ofstream & f, double t, const manif::SE3d & T)
  {
    const Eigen::Vector3d rpy = toRpy(T.quat());
    f << t << ',' << T.translation().x() << ',' << T.translation().y() << ','
      << T.translation().z() << ',' << rpy.x() << ',' << rpy.y() << ',' << rpy.z();
  }

  // Projects a fix into the map and records the grid convergence there, which
  // every true-north heading needs. The first fix sets the origin if the
  // parameter did not.
  Eigen::Vector3d toMap(double lat, double lon, double alt)
  {
    if (!projection_.ready()) {
      projection_.setOrigin(lat, lon, alt);
      RCLCPP_INFO(get_logger(), "map origin set to first fix: %.8f %.8f %.3f", lat, lon, alt);
    }
    return projection_.forward(lat, lon, alt, gamma_);
  }

  void fault(const char* message, unsigned char level) {
    const double now = get_clock()->now().seconds();
    if (now > fault_until_ || level >= fault_level_) {
      fault_message_ = message;
      fault_level_ = level;
    }
    fault_until_ = now + 2.0;  // keep sub-second faults visible to the 1 Hz timer
    ++fault_count_;
  }

  bool ordered(double t, double & last) {
    if (last > 0.0 && t <= last) { fault("duplicate / out-of-order sensor message", 1); return false; }
    last = t;
    return true;
  }

  void onFix(const sbg_driver::msg::SbgGpsPos & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    if (!ordered(t, last_raw_fix_t_)) { recovery_.invalidate(t); return; }
    // status 0 = SOL_COMPUTED; anything else is the receiver saying "no fix".
    if (m.status.status != 0 || !std::isfinite(m.latitude) || !std::isfinite(m.longitude) || !std::isfinite(m.altitude)) {
      recovery_.invalidate(t); return;
    }
    last_valid_gnss_t_ = t;
    const Eigen::Vector3d a(m.position_accuracy.x, m.position_accuracy.y, m.position_accuracy.z);
    Fix f{t, toMap(m.latitude, m.longitude, m.altitude), a};
    const double reference = std::max(get_clock()->now().seconds(), recovery_time_);
    const bool receiver_valid = m.status.type >= 2 && m.status.type <= 10 &&
      m.status.ifm != 4 && m.status.spoofing < 3 && m.status.osnma != 5;
    const bool fresh = reference >= t && reference-t <= .5;
    f.recovery_valid = receiver_valid && fresh && a.allFinite() && a.minCoeff() > 0 &&
      a.maxCoeff() <= recovery_.max_std_m;
    if (receiver_valid && fresh && a.allFinite() && a.minCoeff() > 0) recovery_.received(t);
    if (!f.recovery_valid) recovery_.invalidate(t);
    for (int i = 0; i < 3; ++i) {
      const double s = std::isfinite(a(i)) && a(i) > 0.0 ? a(i) : 1.0;
      f.sd(i) = std::max(r_gnss_floor_, r_gnss_scale_ * s);
    }
    if (gnss_csv_.is_open()) {
      gnss_csv_ << t << ',' << f.p.x() << ',' << f.p.y() << ',' << f.p.z() << ',' << a.x() << ','
                << a.y() << ',' << a.z() << ',' << int(m.status.type) << ",1\n";
    }
    core_trace_.fix(f);
    core_.addFix(f);
  }

  void onVel(const sbg_driver::msg::SbgGpsVel & m)
  {
    if (!ordered(rclcpp::Time(m.header.stamp).seconds(), last_raw_vel_t_)) return;
    if (m.status.vel_status != 0) {return;}  // SOL_COMPUTED only
    // ENU velocity: course is the direction of travel, which is the heading
    // only while moving -- the update gates on speed. Convergence from the
    // latest fix: it changes by millidegrees per kilometre.
    const double speed = std::hypot(m.velocity.x, m.velocity.y);
    const double sv = std::hypot(m.velocity_accuracy.x, m.velocity_accuracy.y);
    // NED (north, east) -> ENU (east, north)
    const double ve = sbg_ned_ ? m.velocity.y : m.velocity.x;
    const double vn = sbg_ned_ ? m.velocity.x : m.velocity.y;
    Course c{rclcpp::Time(m.header.stamp).seconds(),
      std::atan2(vn, ve) + gamma_,
      speed > 1e-3 ? std::atan2(sv, speed) : M_PI, speed};
    if (vel_csv_.is_open()) {
      vel_csv_ << c.t << ',' << c.speed << ',' << c.yaw << ',' << c.sd << '\n';
    }
    core_trace_.course(2, c);
    gps_speed_ = speed;
    gps_speed_t_ = c.t;
    core_.addCourse(c);
  }

  Eigen::Quaterniond quat(const sbg_driver::msg::SbgEkfQuat & m) const
  {
    const Eigen::Quaterniond q(
      m.quaternion.w, m.quaternion.x, m.quaternion.y, m.quaternion.z);
    return sbg_ned_ ? nedFrdToEnuFlu(q.normalized()) : q.normalized();
  }

  void onQuat(const sbg_driver::msg::SbgEkfQuat & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    if (!ordered(t, last_raw_quat_t_)) return;
    const auto & q = m.quaternion;
    const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(norm2) || norm2 < 1e-12) { fault("invalid INS quaternion", 2); return; }
    if (m.status.heading_valid) last_valid_ins_heading_t_ = t;
    quat_buf_.push_back(m);
    while (quat_buf_.size() > 1000) {quat_buf_.pop_front();}
    if (pending_nav_t_ >= 0.0 && std::abs(t - pending_nav_t_) <= 0.01) {
      const double tn = pending_nav_t_;
      pending_nav_t_ = -1.0;
      handleNav(tn, pending_nav_);
    }

    // INS heading as its own measurement, at the LIO rate. It is the heading of
    // the Ellipse-D body, the frame the filter predicts through E.
    if (!use_ins_heading_ || !m.status.heading_valid || !projection_.ready() ||
      t - last_ins_heading_t_ < 0.1)
    {
      return;
    }
    last_ins_heading_t_ = t;
    const Eigen::Vector3d f = toGrid(quat(m), gamma_) * Eigen::Vector3d::UnitX();
    const double sd = std::isfinite(m.accuracy.z) ? m.accuracy.z : M_PI;
    const Course heading{t, std::atan2(f.y(), f.x()), sd, 0.0};
    core_trace_.course(4, heading);
    core_.addInsHeading(heading);
  }

  void onNav(const sbg_driver::msg::SbgEkfNav & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    if (!ordered(t, last_raw_nav_t_)) return;
    ins_mode_ = m.status.solution_mode;
    pending_nav_t_ = -1.0;
    handleNav(t, m);
  }

  // The ekf_quat with the same stamp may not be handled yet (executor order):
  // keep this sample and retry it from onQuat.
  void handleNav(double t, const sbg_driver::msg::SbgEkfNav & m)
  {
    if (!nearestQuat(t)) {pending_nav_ = m; pending_nav_t_ = t;}
    storeInsVelocity(t, m);
    if (!use_ins_ || m.status.solution_mode < ins_min_mode_ || !m.status.position_valid ||
      !m.status.attitude_valid || !m.status.heading_valid)
    {
      return;
    }
    if (!std::isfinite(m.latitude) || !std::isfinite(m.longitude) || !std::isfinite(m.altitude)) {
      fault("invalid INS position", 2); return;
    }
    if (t - last_ins_pose_t_ < 0.1) {return;}  // the LIO rate is enough
    // Attitude from the quaternion log nearest this navigation sample.
    const sbg_driver::msg::SbgEkfQuat * q = nearestQuat(t);
    if (!q) {return;}
    last_ins_pose_t_ = t;

    const Eigen::Vector3d p = toMap(m.latitude, m.longitude, m.altitude);
    InsPose ins{t, manif::SE3d(p, toGrid(quat(*q), gamma_)), Matrix6d::Zero()};
    const std::array<double, 6> sd{m.position_accuracy.x, m.position_accuracy.y,
      m.position_accuracy.z, q->accuracy.x, q->accuracy.y, q->accuracy.z};
    for (int i = 0; i < 6; ++i) {
      ins.R(i, i) = std::max(std::isfinite(sd[i]) ? sd[i] * sd[i] : 1e6, r_floor_(i, i));
    }
    last_valid_ins_pose_t_ = t;
    core_trace_.ins(ins);
    core_.addIns(ins);
  }

  // ekf_quat sample nearest t, within 10 ms.
  const sbg_driver::msg::SbgEkfQuat * nearestQuat(double t) const
  {
    const sbg_driver::msg::SbgEkfQuat * q = nullptr;
    double q_dt = 0.01;
    for (const auto & s : quat_buf_) {
      const double dt = std::abs(rclcpp::Time(s.header.stamp).seconds() - t);
      if (dt <= q_dt) {q = &s; q_dt = dt;}
    }
    return q;
  }

  // ekf_nav velocity (world) -> SBG body, with the attitude of the nearest
  // ekf_quat sample. Kept only while the INS reports a valid velocity.
  void storeInsVelocity(double t, const sbg_driver::msg::SbgEkfNav & m)
  {
    if (m.status.solution_mode < ins_min_mode_ || !m.status.velocity_valid) {ins_vel_t_ = -1.0; return;}
    const sbg_driver::msg::SbgEkfQuat * q = nearestQuat(t);
    if (!q) {return;}
    const auto & v = m.velocity;
    // NED (north, east, down) -> ENU (east, north, up) when the driver runs use_enu: false
    const Eigen::Vector3d v_world = sbg_ned_ ? Eigen::Vector3d(v.y, v.x, -v.z) : Eigen::Vector3d(v.x, v.y, v.z);
    if (!v_world.allFinite()) {return;}
    ins_vel_sbg_ = quat(*q).inverse() * v_world;
    const auto & a = m.velocity_accuracy;
    ins_vel_var_ = std::pow(std::max({a.x, a.y, a.z, 0.01}), 2);
    ins_vel_t_ = t;
  }

  // INS velocity at base_link in base_link axes: rotate through the extrinsic
  // and add the lever-arm term w x r (w from the LIO gyro, r = base - SBG).
  bool insVelocityAtBase(double t, const nav_msgs::msg::Odometry & lio, Eigen::Vector3d & v_base) const
  {
    if (ins_vel_t_ < 0.0 || std::abs(t - ins_vel_t_) > ins_velocity_max_age_) {return false;}
    const auto & w = lio.twist.twist.angular;
    const Eigen::Vector3d w_base(w.x, w.y, w.z);
    const Eigen::Matrix3d R = extrinsic_.rotation();          // base <- SBG body
    const Eigen::Vector3d r = -extrinsic_.translation();       // base origin relative to SBG, base axes
    v_base = R * ins_vel_sbg_ + w_base.cross(r);
    return v_base.allFinite();
  }

  // Speed-difference limit: the absolute floor at low speed, the ratio at high
  // speed (a fixed ratio alone false-alarms on normal 0.15 m/s noise at 3 m/s).
  double speedLimit(double abs_mps, double ratio) const
  {
    return std::max(abs_mps, ratio * speed_ref_);
  }

  // Smoothed LIO - INS speed, above speed_check_min_speed only.
  void updateSpeedCheck(const nav_msgs::msg::Odometry & lio, double t)
  {
    const auto & l = lio.twist.twist.linear;
    const Eigen::Vector3d v_lio(l.x, l.y, l.z);
    Eigen::Vector3d v_ins;
    double lio_speed = 0.0, ref_speed = 0.0;
    std::string source;
    bool vertical = false;
    if (insVelocityAtBase(t, lio, v_ins)) {
      lio_speed = v_lio.norm(); ref_speed = v_ins.norm(); source = "ekf_nav"; vertical = true;
    } else if (gps_speed_t_ >= 0.0 && std::abs(t - gps_speed_t_) <= 0.5) {
      lio_speed = std::hypot(l.x, l.y); ref_speed = gps_speed_; source = "gps_vel (horizontal, antenna)";
    } else {
      return;
    }
    if (!std::isfinite(lio_speed) || ref_speed < speed_check_min_speed_) {return;}
    const double dt = speed_check_t_ > 0.0 ? std::clamp(t - speed_check_t_, 0.0, 1.0) : 1.0;
    const double a = speed_check_valid_ ? dt / (speed_check_tau_ + dt) : 1.0;
    speed_diff_ += a * ((lio_speed - ref_speed) - speed_diff_);
    speed_ratio_ += a * (lio_speed / ref_speed - speed_ratio_);
    speed_ref_ += a * (ref_speed - speed_ref_);
    vz_valid_ = vertical;
    if (vertical) {vz_diff_ += a * ((v_lio.z() - v_ins.z()) - vz_diff_);}
    // ERROR only once the error condition has held for speed_error_hold_s.
    const bool bad = std::abs(speed_diff_) > speedLimit(speed_diff_error_, speed_ratio_error_) ||
      (vz_valid_ && std::abs(vz_diff_) > vz_diff_error_);
    if (!bad) {speed_bad_since_ = -1.0;} else if (speed_bad_since_ < 0.0) {speed_bad_since_ = t;}
    speed_check_t_ = t;
    speed_check_valid_ = true;
    speed_check_source_ = source;
  }

  // Output on LIO arrival with the current alignment; the core applies any
  // measurement this pose makes coverable first.
  void onLio(const nav_msgs::msg::Odometry & msg)
  {
    const double t = rclcpp::Time(msg.header.stamp).seconds() + lio_time_offset_;
    const auto & q = msg.pose.pose.orientation;
    const auto & p = msg.pose.pose.position;
    const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(norm2) || norm2 < 1e-12 ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      fault("invalid LIO pose", 2); return;
    }
    // Bag /clock can lag a burst of delivered sensor messages. Use the latest
    // independent input stamp as well; a lone LIO time jump still fails.
    const double reference_t = std::max({get_clock()->now().seconds(),
      last_raw_fix_t_, last_raw_vel_t_, last_raw_nav_t_, last_raw_quat_t_});
    if (lio_future_tolerance_ > 0.0 && t > reference_t + lio_future_tolerance_) {
      fault("LIO timestamp in future", 2); return;
    }
    manif::SE3d L;
    const auto result = lio_guard_.accept(t, fromMsg(msg.pose.pose), L);
    if (result == LioGuard::Invalid || result == LioGuard::Old) {
      fault("invalid / duplicate / out-of-order LIO", 1); return;
    }
    if (result == LioGuard::Rebased) {++lio_resets_; fault("LIO frame reset bridged", 2);}
    if (lio_csv_.is_open()) {poseFields(lio_csv_, t, L); lio_csv_ << '\n';}
    recovery_time_ = t;
    core_trace_.lio(t, L);
    if (core_.addLio(t, L)) {
      if (last_lio_t_ > 0.0 && t - last_lio_t_ > health_lio_timeout_)
        fault("LIO gap recovered", 2);  // retain gaps between health timer ticks
      last_lio_t_ = t;
      updateSpeedCheck(msg, t);
      if (core_.filter.initialized()) publish(msg, t, L);
      else if (publish_before_fix_) publishPassthrough(msg, L);
    }
  }

  // Before the first fix: map = odom. Pose and covariance are the LIO's, so
  // they carry no global accuracy; health says so.
  void publishPassthrough(const nav_msgs::msg::Odometry & lio, const manif::SE3d & L)
  {
    const manif::SE3d T_map_odom = lio_guard_.rebased() ? lio_guard_.rebase() : manif::SE3d::Identity();
    nav_msgs::msg::Odometry out = lio;
    out.header.frame_id = map_frame_;
    out.child_frame_id = base_frame_;
    toMsg(T_map_odom * L, out.pose.pose);
    pub_odom_->publish(out);
    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = lio.header.stamp;
      tf.header.frame_id = map_frame_;
      tf.child_frame_id = odom_frame_;
      geometry_msgs::msg::Pose p;
      toMsg(T_map_odom, p);
      tf.transform.translation.x = p.position.x;
      tf.transform.translation.y = p.position.y;
      tf.transform.translation.z = p.position.z;
      tf.transform.rotation = p.orientation;
      tf_->sendTransform(tf);
    }
  }

  void publish(const nav_msgs::msg::Odometry & lio, double t, const manif::SE3d & L)
  {
    const auto & stamp = lio.header.stamp;
    // Limit translation toward the internal target, preserving the existing
    // blended orientation. Stacking translation blends would pull publication
    // backwards after a re-anchor.
    const auto internal_pose = core_.filter.alignment() * L;
    const auto target = publicationTarget(core_, output_guard_, L);
    const auto previous = output_guard_.output();
    manif::SE3d alignment = output_guard_.apply(t, L, target);
    const Eigen::Vector3d lag = internal_pose.translation() - (alignment*L).translation();
    if (recovery_.offset_m > 0 && lag.norm() > recovery_.offset_m &&
        recovery_.qualification(t) >= recovery_.confirm_s) {
      // INS or another update may have moved the target after the last GNSS
      // callback. Recheck its agreement at publication without adding a fix or
      // refreshing qualification/health from this repeated observation.
      const auto gate = core_.gnssGate(recovery_fix_, recovery_lio_);
      if (!gate.accepted || !std::isfinite(gate.nis) || gate.nis < 0 || gate.nis > 9)
        recovery_.invalidate();
    }
    if (recovery_.update(t, lag)) {
      alignment = target;
      recovery_.reanchor_jump_m = (internal_pose.translation() - (previous*L).translation()).norm();
      output_guard_.reset(t, alignment);
    }
    const manif::SE3d T_map_base = alignment * L;
    const manif::SE3d T_map_odom = lio_guard_.rebased() ? alignment * lio_guard_.rebase() : alignment;

    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = map_frame_;
    out.child_frame_id = base_frame_;
    toMsg(T_map_base, out.pose.pose);
    // Twist is stated in the body (child_frame_id), which the map -> odom
    // alignment does not touch: the LIO's twist and its covariance carry over.
    out.twist = lio.twist;
    Eigen::Vector3d v_ins;
    if (twist_from_ins_ && insVelocityAtBase(t, lio, v_ins)) {
      out.twist.twist.linear.x = v_ins.x();
      out.twist.twist.linear.y = v_ins.y();
      out.twist.twist.linear.z = v_ins.z();
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {out.twist.covariance[i * 6 + j] = i == j ? ins_vel_var_ : 0.0;}
      }
    }
    // P is stated at the vehicle in map axes (the filter's pivot), which is
    // what nav_msgs expects of a pose covariance.
    const Matrix6d & P = core_.filter.covariance();
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {out.pose.covariance[i * 6 + j] = P(i, j);}
    }
    pub_odom_->publish(out);
    if (recovery_csv_.is_open()) {
      recovery_csv_ << t << ',' << rclcpp::Time(stamp).seconds();
      for (const auto & pose : {L, fromMsg(lio.pose.pose), alignment,
                               core_.filter.alignment()*L, T_map_base, T_map_odom}) {
        const auto p = pose.translation(); const auto q = pose.quat();
        recovery_csv_ << ',' << p.x() << ',' << p.y() << ',' << p.z()
          << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
      }
      const auto bias = core_.filter.insBias();
      recovery_csv_ << ',' << bias.x() << ',' << bias.y() << ',' << bias.z();
      const auto augmented = core_.filter.augmentedCovariance();
      for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) recovery_csv_ << ',' << augmented(i,j);
      // Always log actual internal-to-published lag, including legacy blend OFF-profile lag.
      const Eigen::Vector3d lag = (core_.filter.alignment()*L).translation()-T_map_base.translation();
      recovery_csv_ << ',' << lag.x() << ',' << lag.y() << ',' << lag.z() << ',' << lag.norm()
        << ',' << recovery_.mode(t) << ',' << recovery_.expectedSettleTime(output_guard_.speed, output_guard_.acceleration)
        << ',' << recovery_.qualification(t) << ',' << recovery_.reanchor_count
        << ',' << recovery_.reanchor_stamp << ',' << recovery_.reanchor_jump_m << ','
        << (recovery_.reanchor_count ? "qualified_gnss_return" : "none") << '\n';
    }

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = map_frame_;
      tf.child_frame_id = odom_frame_;
      geometry_msgs::msg::Pose p;
      toMsg(T_map_odom, p);
      tf.transform.translation.x = p.position.x;
      tf.transform.translation.y = p.position.y;
      tf.transform.translation.z = p.position.z;
      tf.transform.rotation = p.orientation;
      tf_->sendTransform(tf);
    }

    if (fused_csv_.is_open()) {
      poseFields(fused_csv_, t, T_map_base);
      for (int i = 0; i < 6; ++i) {fused_csv_ << ',' << std::sqrt(std::max(0.0, P(i, i)));}
      const Eigen::Vector3d mo = toRpy(T_map_odom.quat());
      fused_csv_ << ',' << T_map_odom.translation().x() << ',' << T_map_odom.translation().y()
                 << ',' << T_map_odom.translation().z() << ',' << mo.x() << ',' << mo.y()
                 << ',' << mo.z() << '\n';
    }
  }

  InputHealth inputHealth() const
  {
    return {use_gnss_, use_ins_heading_, last_valid_gnss_t_, last_valid_ins_heading_t_,
      health_fix_timeout_, fault_until_, fault_level_, fault_message_, use_ins_, last_valid_ins_pose_t_};
  }

  // One status a supervisor can act on. ERROR: do not use the pose. WARN: the
  // pose is dead reckoning on the LIO, or its uncertainty has grown.
  // Every call publishes /localization/health; publish_diag adds /diagnostics.
  void publishHealth(bool publish_diag = true)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const double now = get_clock()->now().seconds();
    const Matrix6d & P = core_.filter.covariance();
    // Per axis, as av_msgs/LocalizationHealth and the supervisor's limit define it.
    const double sd_xy = std::sqrt(std::max({0.0, P(0, 0), P(1, 1)}));
    const double sd_yaw = std::sqrt(std::max(0.0, P(5, 5))) / kD2r;
    auto age = [now](double t) {return t > 0.0 ? now - t : -1.0;};  // -1: never seen
    const double lio_age = age(last_lio_t_);
    const double fix_age = age(core_.last_fix_t);

    DiagnosticStatus s;
    s.name = "se3_global_fusion: localization";
    s.hardware_id = map_frame_;
    s.level = DiagnosticStatus::OK;
    s.message = "fused";
    // sv: the same evaluation as the supervisor gets it on /localization/health.
    // Two conditions are not degradations there: the LIO passthrough before the
    // first fix (the leader trail lives in odom), and INS heading loss while the
    // GNSS course fallback works. /diagnostics still reports both as WARN.
    DiagnosticStatus sv;
    sv.level = DiagnosticStatus::OK;
    sv.message = s.message;
    std::vector<std::pair<unsigned char, std::string>> causes;  // for reason_code_secondary
    auto worst = [&](unsigned char level, const char * why, bool supervisor = true) {
        causes.emplace_back(level, why);
        if (level > s.level) {s.level = level; s.message = why;}
        if (supervisor && level > sv.level) {sv.level = level; sv.message = why;}
      };
    inputHealth().report(now, s);
    if (s.level > DiagnosticStatus::OK) {causes.emplace_back(s.level, s.message);}
    auto no_heading = inputHealth();
    no_heading.use_ins_heading = false;
    no_heading.report(now, sv);
    bool lio_speed_error = false;
    if (!core_.filter.initialized()) {
      // last_lio_t_, not lio_age >= 0: a LIO stamp a few ms ahead of the node
      // clock gives a negative age and is fresh, not missing.
      if (publish_before_fix_ && last_lio_t_ > 0.0 && lio_age <= health_lio_timeout_) {
        worst(DiagnosticStatus::WARN, "no global fix yet: map = odom (LIO passthrough)", false);
      } else {
        worst(DiagnosticStatus::ERROR, "not initialized");
      }
    } else {
      if (lio_age > health_lio_timeout_) {worst(DiagnosticStatus::ERROR, "LIO stale");}
      if (sd_xy > health_error_sd_) {
        worst(DiagnosticStatus::ERROR, "position uncertainty too large");
      }
      if (fix_age > health_fix_timeout_) {
        worst(DiagnosticStatus::WARN, "no position fix, LIO dead reckoning");
      }
      if (sd_xy > health_warn_sd_) {worst(DiagnosticStatus::WARN, "position uncertainty high");}
    }
    // The Ellipse-D's own view of itself: a GNSS antenna or receiver fault
    // shows here before the fixes stop.
    if (have_status_) {
      const auto & g = sbg_status_.status_general;
      if (!g.main_power || !g.imu_power || !g.gps_power || !g.settings || !g.temperature) {
        worst(DiagnosticStatus::WARN, "Ellipse-D reports a fault (/sbg/status)");
      }
      kv_bool("sbg_gps1_pos_recv", sbg_status_.status_aiding.gps1_pos_recv, s);
      kv_bool("sbg_gps1_hdt_recv", sbg_status_.status_aiding.gps1_hdt_recv, s);
    }
    if (speed_check_valid_ && now - speed_check_t_ <= 1.0) {
      if (speed_bad_since_ >= 0.0 && speed_check_t_ - speed_bad_since_ >= speed_error_hold_) {
        worst(DiagnosticStatus::ERROR, "LIO velocity disagrees with INS");
        lio_speed_error = true;
      } else if (std::abs(speed_diff_) > speedLimit(speed_diff_warn_, speed_ratio_warn_) ||
        (vz_valid_ && std::abs(vz_diff_) > vz_diff_warn_))
      {
        worst(DiagnosticStatus::WARN, "LIO velocity disagrees with INS");
      }
    }
    const auto source_level = s.level;
    const auto source_message = s.message;
    // tick() can invalidate a re-anchor qualification, so it keeps its old
    // call rate: the 20 Hz health path must not change the fused output.
    if (publish_diag) {recovery_.tick(now);}
    if (recovery_.converging()) worst(DiagnosticStatus::WARN, "alignment converging");
#ifdef SE3_HAVE_AV_MSGS
    publishLocalizationHealth(now, s, sv, causes, lio_age, fix_age, sd_xy, lio_speed_error);
#endif
    if (!publish_diag) {return;}
    auto text_kv = [&](const char * k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue e; e.key = k; e.value = v; s.values.push_back(e);
    };
    auto kv = [&](const char * k, double v) {
        diagnostic_msgs::msg::KeyValue e;
        e.key = k;
        e.value = std::to_string(v);
        s.values.push_back(e);
      };
    kv("source_level", source_level);
    kv("map_georeferenced", core_.filter.initialized() ? 1.0 : 0.0);
    text_kv("source_message", source_message);
    kv("position_std_xy_m", sd_xy);
    kv("yaw_std_deg", sd_yaw);
    kv("lio_age_s", lio_age);
    kv("fix_age_s", fix_age);
    kv("heading_age_s", age(core_.last_heading_t));
    kv("gnss_age_s", age(last_valid_gnss_t_));
    kv("ins_heading_age_s", age(last_valid_ins_heading_t_));
    kv("ins_pose_age_s", age(last_valid_ins_pose_t_));
    kv("output_alignment_lag_m", output_guard_.lag());
    text_kv("mode", recovery_.mode(now));
    text_kv("covariance_scope", "internal_estimate_uncertainty; not published_error_bound");
    text_kv("settle_time_scope", "stationary_target_estimate; not assured ETA");
    text_kv("lag_xyz_m", std::to_string(recovery_.lag_xyz.x()) + "," +
      std::to_string(recovery_.lag_xyz.y()) + "," + std::to_string(recovery_.lag_xyz.z()));
    kv("lag_norm_m", recovery_.lag_xyz.norm());
    kv("correction_speed_mps", output_guard_.velocity().norm());
    kv("correction_accel_mps2", output_guard_.correctionAcceleration());
    kv("expected_settle_s", recovery_.expectedSettleTime(output_guard_.speed, output_guard_.acceleration));
    kv("qualification_s", recovery_.qualification(now));
    kv("reanchor_count", recovery_.reanchor_count);
    kv("reanchor_stamp", recovery_.reanchor_stamp);
    kv("reanchor_jump_m", recovery_.reanchor_jump_m);
    text_kv("reanchor_reason", recovery_.reanchor_count ? "qualified_gnss_return" : "none");
    kv("input_faults", fault_count_);
    kv("lio_frame_resets", lio_resets_);
    const bool speed_fresh = speed_check_valid_ && now - speed_check_t_ <= 1.0;
    kv("lio_ins_speed_diff_mps", speed_fresh ? speed_diff_ : 0.0);
    kv("lio_ins_speed_ratio", speed_fresh ? speed_ratio_ : 1.0);
    kv("lio_ins_vz_diff_mps", speed_fresh && vz_valid_ ? vz_diff_ : 0.0);
    text_kv("speed_check_source", speed_fresh ? speed_check_source_ : "none (slow or no INS)");
    kv("updates_accepted", core_.accepted);
    kv("updates_gated", core_.rejected);
    kv("measurement_rewinds", core_.rewinds);
    kv("measurements_too_late", core_.late_dropped);
    kv("measurements_duplicate", core_.duplicate_dropped);
    kv("core_invalid_inputs", core_.invalid_dropped);
    kv("reanchors", core_.reanchors);
    kv("ins_solution_mode", ins_mode_);
    // The map frame, for consumers that convert map x/y back to lat/lon (the HMI
    // satellite map). tm: WGS84 transverse Mercator, scale 1, central meridian =
    // origin longitude; utm: map_utm_zone. map = projection(fix) - projection(origin),
    // z = alt - origin alt. nan until georeferenced (map = odom before that).
    const bool origin_valid = core_.filter.initialized() && projection_.ready();
    auto deg_kv = [&](const char * k, double v) {
        char b[32];
        std::snprintf(b, sizeof b, "%.9f", v);
        text_kv(k, origin_valid ? b : "nan");
      };
    deg_kv("map_origin_lat_deg", projection_.lat0());
    deg_kv("map_origin_lon_deg", projection_.lon0());
    deg_kv("map_origin_alt_m", projection_.alt0());
    text_kv("map_projection", projection_.utm() ? "utm" : "tm");
    if (projection_.utm()) {kv("map_utm_zone", projection_.zone());}

    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = get_clock()->now();
    a.status.push_back(s);
    pub_diag_->publish(a);
  }

#ifdef SE3_HAVE_AV_MSGS
  // The /diagnostics judgement in av_msgs terms, with the sv exceptions above. What this node cannot
  // see stays at its nominal value: the Ouster / RoboSense input bits (only
  // Car-KILO reads them), and whether the LIO has converged (lio_ok is "fresh
  // and its speed agrees with the INS").
  void publishLocalizationHealth(
    double now, const diagnostic_msgs::msg::DiagnosticStatus & s,
    const diagnostic_msgs::msg::DiagnosticStatus & sv,
    std::vector<std::pair<unsigned char, std::string>> causes,
    double lio_age, double fix_age, double sd_xy, bool lio_speed_error)
  {
    using LH = av_msgs::msg::LocalizationHealth;
    using diagnostic_msgs::msg::DiagnosticStatus;
    const bool georef = core_.filter.initialized();
    const bool lio_fresh = last_lio_t_ > 0.0 && lio_age <= health_lio_timeout_;  // age < 0: clock skew
    const Matrix6d & P = core_.filter.covariance();

    LH h;
    h.header.stamp = get_clock()->now();
    h.header.frame_id = map_frame_;
    std::string tf_error;  // passed only to keep canTransform from logging at 20 Hz
    h.tf_ready = tf_buffer_->canTransform(map_frame_, base_frame_, tf2::TimePointZero, &tf_error);
    h.lio_ok = h.local_odometry_valid = lio_fresh && !lio_speed_error;
    // As for the LIO: a fix stamped ahead of the node clock (negative age) is fresh.
    const bool fix_fresh = core_.last_fix_t > 0.0 && fix_age <= health_fix_timeout_;
    h.global_ekf_ok = georef && fix_fresh && sd_xy <= health_error_sd_;
    h.global_odometry_valid = h.global_ekf_ok && h.lio_ok && sv.level < DiagnosticStatus::ERROR;
    h.map_georeferenced = georef;
    h.fix_age_s = core_.last_fix_t > 0.0 ? std::max(0.0, fix_age) : -1.0;  // -1: never
    const bool ins_live = now - core_.lastInsUsed() < 1.0;  // FusionCore's own INS window
    h.position_source = ins_live ? LH::POSITION_SOURCE_INS :
      fix_fresh ? LH::POSITION_SOURCE_GNSS : LH::POSITION_SOURCE_NONE;
    const bool heading_fresh = core_.last_heading_t > 0.0 &&
      now - core_.last_heading_t <= health_fix_timeout_;
    h.heading_source = ins_live || now - core_.lastInsHeadingUsed() < 1.0 ? LH::HEADING_SOURCE_INS :
      heading_fresh ? LH::HEADING_SOURCE_COURSE : LH::HEADING_SOURCE_NONE;
    h.speed_check_valid = speed_check_valid_ && now - speed_check_t_ <= 1.0;
    h.lio_ins_speed_diff_mps = h.speed_check_valid ? speed_diff_ : 0.0;
    h.lio_ins_speed_ratio = h.speed_check_valid ? speed_ratio_ : 1.0;

    const auto stale = [now](bool used, double last, double timeout) {
        return used && (last <= 0.0 || now - last > timeout);
      };
    if (stale(use_gnss_, last_valid_gnss_t_, health_fix_timeout_)) {h.input_mask |= LH::INPUT_SBG_GNSS;}
    if (stale(use_ins_, last_valid_ins_pose_t_, 1.0) ||
      stale(use_ins_heading_, last_valid_ins_heading_t_, 1.0))
    {
      h.input_mask |= LH::INPUT_SBG_INS;
    }

    // +inf, not the filter's prior, while map = odom: no global estimate yet.
    constexpr float inf = std::numeric_limits<float>::infinity();
    h.position_stddev_m = georef ? std::sqrt(std::max({0.0, P(0, 0), P(1, 1)})) : inf;
    h.heading_stddev_rad = georef ? std::sqrt(std::max(0.0, P(5, 5))) : inf;

    if (!lio_fresh || lio_speed_error) {
      h.localization_mode = LH::MODE_INVALID;
    } else if (!georef) {
      h.localization_mode = LH::MODE_LOCAL_ONLY;  // map = odom passthrough
    } else {
      h.localization_mode = h.global_odometry_valid ? LH::MODE_GLOBAL : LH::MODE_DEAD_RECKONING;
    }

    // Informational when OK: the passthrough / heading-fallback text stays visible.
    std::string reason = sv.level > DiagnosticStatus::OK ? sv.message : s.message;
    if (!h.tf_ready) {
      causes.emplace_back(DiagnosticStatus::WARN, "transform " + map_frame_ + " -> " + base_frame_ +
        " not available");
      if (sv.level == DiagnosticStatus::OK) {reason = causes.back().second;}
    }
    if (last_lio_t_ > 0.0 && !lio_fresh) {
      h.overall_status = LH::STATUS_STALE;
    } else if (!georef && !(publish_before_fix_ && lio_fresh)) {
      h.overall_status = LH::STATUS_INITIALIZING;  // waiting for the LIO or the first fix
    } else if (sv.level >= DiagnosticStatus::ERROR) {
      h.overall_status = LH::STATUS_ERROR;
    } else if (sv.level == DiagnosticStatus::WARN || !h.tf_ready) {
      h.overall_status = LH::STATUS_DEGRADED;
    } else {
      h.overall_status = LH::STATUS_OK;
    }

    h.reason = reason;
    h.reason_code = reasonCode(reason);
    std::stable_sort(causes.begin(), causes.end(),
      [](const auto & a, const auto & b) {return a.first > b.first;});
    for (const auto & c : causes) {
      const uint16_t code = reasonCode(c.second);
      if (code != LH::REASON_NONE && code != h.reason_code) {h.reason_code_secondary = code; break;}
    }
    pub_loc_health_->publish(h);
  }
#endif  // SE3_HAVE_AV_MSGS

  static void kv_bool(const char * k, bool v, diagnostic_msgs::msg::DiagnosticStatus & s)
  {
    diagnostic_msgs::msg::KeyValue e;
    e.key = k;
    e.value = v ? "true" : "false";
    s.values.push_back(e);
  }

  FusionCore core_;
  CoreTrace core_trace_;
  LioGuard lio_guard_;
  OutputGuard output_guard_;
  OutputRecovery recovery_;
  double recovery_time_{0.0};
  Fix recovery_fix_{0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones()};
  manif::SE3d recovery_lio_{manif::SE3d::Identity()};
  manif::SE3d extrinsic_{manif::SE3d::Identity()};
  double output_blend_s_{0.0};
  double lio_future_tolerance_{0.0};
  double last_raw_fix_t_{0.0}, last_raw_vel_t_{0.0}, last_raw_nav_t_{0.0}, last_raw_quat_t_{0.0};
  double last_valid_gnss_t_{0.0}, last_valid_ins_heading_t_{0.0};
  double last_valid_ins_pose_t_{0.0};
  unsigned ins_unavailable_{0};
  double fault_until_{-1.0};
  unsigned char fault_level_{0};
  std::string fault_message_;
  long fault_count_{0}, lio_resets_{0};
  Matrix6d r_floor_;
  std::deque<sbg_driver::msg::SbgEkfQuat> quat_buf_;
  sbg_driver::msg::SbgEkfNav pending_nav_;  // ekf_nav waiting for its ekf_quat
  double pending_nav_t_{-1.0};
  sbg_driver::msg::SbgStatus sbg_status_;
  bool have_status_{false};

  MapProjection projection_;
  double gamma_{0.0};  // grid convergence at the latest fix, radians
  double lio_time_offset_{0.0};
  bool publish_tf_{true}, publish_before_fix_{false}, use_gnss_{true}, use_course_{true}, use_ins_{false};
  bool use_ins_heading_{false}, sbg_ned_{false};
  double r_gnss_scale_{1.0}, r_gnss_floor_{0.1};
  double heading_min_speed_{5.0}, heading_sd_min_{0.0}, heading_max_dt_{0.15}, heading_offset_{0.0};
  double ins_heading_sd_min_{0.0}, last_ins_heading_t_{0.0}, last_ins_pose_t_{0.0};
  // Speed check and INS output velocity.
  double speed_check_min_speed_{2.0}, speed_check_tau_{1.0}, speed_diff_warn_{0.5};
  double speed_diff_error_{1.5}, ins_velocity_max_age_{0.2};
  bool twist_from_ins_{false}, speed_check_valid_{false};
  double gps_speed_{0.0}, gps_speed_t_{-1.0};
  Eigen::Vector3d ins_vel_sbg_{Eigen::Vector3d::Zero()};  // INS velocity in the SBG body (FLU)
  double ins_vel_t_{-1.0}, ins_vel_var_{0.0};
  double speed_diff_{0.0}, speed_ratio_{1.0}, speed_check_t_{-1.0};
  double speed_ratio_warn_{0.05}, speed_ratio_error_{0.15}, vz_diff_warn_{0.3}, vz_diff_error_{1.0};
  double speed_error_hold_{2.0}, vz_diff_{0.0}, speed_bad_since_{-1.0};
  bool vz_valid_{false};
  double speed_ref_{0.0};  // smoothed reference (INS) speed for the ratio limit
  std::string speed_check_source_;
  int ins_min_mode_{4}, ins_mode_{-1};
  double health_fix_timeout_{5.0}, health_lio_timeout_{1.0};
  double health_warn_sd_{1.5}, health_error_sd_{5.0};
  double last_lio_t_{0.0};
  std::string map_frame_, odom_frame_, base_frame_;
  std::ofstream lio_csv_, gnss_csv_, vel_csv_, fused_csv_, nis_csv_, recovery_csv_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_lio_;
  rclcpp::Subscription<sbg_driver::msg::SbgGpsPos>::SharedPtr sub_fix_;
  rclcpp::Subscription<sbg_driver::msg::SbgGpsVel>::SharedPtr sub_vel_;
  rclcpp::Subscription<sbg_driver::msg::SbgEkfNav>::SharedPtr sub_nav_;
  rclcpp::Subscription<sbg_driver::msg::SbgEkfQuat>::SharedPtr sub_quat_;
  rclcpp::Subscription<sbg_driver::msg::SbgStatus>::SharedPtr sub_status_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_nis_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
#ifdef SE3_HAVE_AV_MSGS
  rclcpp::Publisher<av_msgs::msg::LocalizationHealth>::SharedPtr pub_loc_health_;
#endif
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr health_timer_, ins_health_timer_, loc_health_timer_;
};

}  // namespace se3_global_fusion

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<se3_global_fusion::FusionNode>());
  rclcpp::shutdown();
  return 0;
}
