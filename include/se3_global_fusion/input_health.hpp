#pragma once

#include <string>

namespace se3_global_fusion
{

// Source diagnostics only: independent of estimator and publication state.
// Levels match diagnostic_msgs (OK=0, WARN=1, ERROR=2).
struct InputHealth
{
  bool use_gnss{true}, use_ins_heading{false};
  double last_gnss{0.0}, last_ins_heading{0.0}, fix_timeout{5.0};
  double fault_until{-1.0};
  unsigned char fault_level{0};
  std::string fault_message;
  bool use_ins_pose{false};
  double last_ins_pose{0.0};
  static constexpr int ins_poll_ms = 100;

  unsigned insUnavailable(double now) const
  {
    return (use_ins_heading && last_ins_heading > 0.0 && now-last_ins_heading > 1.0 ? 1u : 0u) |
      (use_ins_pose && last_ins_pose > 0.0 && now-last_ins_pose > 1.0 ? 2u : 0u);
  }

  // Poll faster than the periodic report, publishing only source transitions.
  // A 1 s stale threshold + 100 ms poll stays inside the 1.2 s detection budget.
  bool insChanged(double now, unsigned & previous) const
  {
    const unsigned current = insUnavailable(now);
    if (current == previous) return false;
    previous = current;
    return true;
  }

  template<class Status>
  void report(double now, Status & s) const
  {
    auto worst = [&](unsigned char level, const char * message) {
      if (level > s.level) {s.level = level; s.message = message;}
    };
    if (now <= fault_until) worst(fault_level, fault_message.c_str());
    if (use_gnss && last_gnss > 0.0 && now-last_gnss > fix_timeout)
      worst(1, "GNSS stale (INS may still aid)");
    // A live source loss must remain visible over an existing innovation WARN.
    // Keep ERROR precedence; on recovery the original warning is visible again.
    const unsigned unavailable = insUnavailable(now);
    if (unavailable && s.level <= 1) {
      s.level = 1;
      s.message = unavailable & 1 ? "INS heading unavailable (course fallback)" :
        "INS pose unavailable (GNSS fallback)";
    }
  }
};

}  // namespace se3_global_fusion
