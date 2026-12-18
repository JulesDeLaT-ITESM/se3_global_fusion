// Pure diagnostic policy; no rclcpp initialization, nodes, or ROS transport.
#include <cassert>
#include <string>
#include "se3_global_fusion/input_health.hpp"

using se3_global_fusion::InputHealth;
struct Status {unsigned char level{0}; std::string message{"fused"};};

int main()
{
  InputHealth h;
  h.use_ins_heading = true;
  h.last_gnss = 100.99;
  h.last_ins_heading = 99.996;
  h.fault_until = 103;
  h.fault_level = 1;
  h.fault_message = "position innovation / gated update";
  Status s;
  h.report(101.01, s);  // Saved A_ins_restart_off: age > 1 s, ongoing WARN.
  assert(s.level == 1);
  assert(s.message == "INS heading unavailable (course fallback)");

  h.fault_level = 2; s = {}; h.report(101.01, s);
  assert(s.level == 2 && s.message == h.fault_message);  // Never hide ERROR.
  h.fault_level = 1;
  h.last_ins_heading = 102; h.last_gnss = 102;
  s = {}; h.report(102.01, s);
  assert(s.level == 1 && s.message == h.fault_message);  // Baseline restored.
  // Keep healthy packets arriving during recovery.
  h.last_ins_heading = 103.1; h.last_gnss = 103.1;
  s = {}; h.report(103.1, s); assert(s.level == 0);

  // Never-seen or disabled sources must not invent an INS restart.
  h.last_ins_heading = 0; s = {}; h.report(103.1, s); assert(s.level == 0);
  h.last_ins_heading = 90; h.use_ins_heading = false;
  s = {}; h.report(103.1, s); assert(s.level == 0);
  h.last_gnss = 90; s = {}; h.report(103.1, s);
  assert(s.level == 1 && s.message == "GNSS stale (INS may still aid)");

  // Sweep watchdog phase: 2 s restart, fresh GNSS and a persistent background
  // WARN, then healthy INS. No ROS executor or sensor stream is needed.
  for (int phase = 0; phase < InputHealth::ins_poll_ms; ++phase) {
    InputHealth restart;
    restart.use_ins_heading = true;
    restart.fault_until = 110;
    restart.fault_level = 1;
    restart.fault_message = "position innovation / gated update";
    unsigned previous = 0;
    double detected = -1, recovered = -1;
    for (int ms = phase; ms <= 5000; ms += InputHealth::ins_poll_ms) {
      const double now = 100 + ms*.001;
      restart.last_gnss = now;
      restart.last_ins_heading = now < 102 ? 99.996 : now;
      if (!restart.insChanged(now, previous)) continue;
      Status report; restart.report(now, report);
      assert(report.level == 1);
      if (report.message == "INS heading unavailable (course fallback)") detected = now;
      else {assert(report.message == restart.fault_message); recovered = now;}
    }
    assert(detected >= 100 && detected-100 <= 1.2);
    assert(recovered >= 102 && recovered-102 <= 3.2);
  }
  // Pose-only users must also hear about a restarted/missing navigation stream.
  h = {}; h.use_ins_pose = true; h.last_ins_pose = 100; h.last_gnss = 101.1;
  s = {}; h.report(101.1, s);
  assert(s.level == 1 && s.message == "INS pose unavailable (GNSS fallback)");
  h.last_ins_pose = 101.1; s = {}; h.report(101.1, s); assert(s.level == 0);
}
