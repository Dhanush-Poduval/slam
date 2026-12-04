#pragma once
/* GPS position filter: the rover's position may only move as far as the
   rover itself could have.

   Why: on 2026-12-04 the rover stood still for minutes while the Tarzan's
   GPS wandered 10-25 m (altitude swinging 40 m). Not spikes -- a smooth
   drift of ~0.7 m/s, 90% of one-second steps under 1.5 m, which is walking
   pace. The old glitch filter (reject jumps over 2 m/s + 8 m) passed every
   one of those fixes, so the Rerun track drew a rover driving around, and
   the GPS course the FSM steers by swung with it: the rover was told to turn
   +1 / -1 rad/s on the spot.

   No filter on GPS alone can tell that drift from real motion. So the caller
   says, for every fix, how far the rover can have moved since the previous
   one (SLAM's displacement while it tracks, else the commanded speed times
   the time), and the estimate may move only that far, plus a slow creep.
   Standing still, it holds and creeps toward the average of the fixes taken
   since it stopped, so a bad first fix does not stay forever. Fixes far
   outside what is possible are rejected outright. Only if a run of them
   agree with each other -- all within a few metres of one spot, as a
   carried rover's would -- does it resync there. A drifting receiver does
   not agree with itself for long: replaying the 2026-12-04 logs, resyncing
   on any 20 rejects in a row followed the drift 16 and 24 m, and on 20 that
   agreed within 3 m it still followed one 20 s excursion 19 m south (it came
   back). A minute of agreement is asked for; carrying the rover is rare,
   and while it is carried SLAM sees the motion anyway.

   While standing still it also measures how far the raw fixes, rejected
   ones included, wander around their mean -- the honest answer to "can we
   trust this GPS right now".

   Header-only, no dependencies: test/gps_filter_test.cpp drives it. */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>

namespace gps {

struct FilterConfig {
  double creep_mps = 0.02; // how fast the estimate may drift with no motion
  double still_m = 0.05;   // motion below this between fixes = standing still
  double glitch_m = 15.0;  // a fix this much beyond the possible is rejected
  int resync_after = 60;   // ... unless this many in a row (~1 min) ...
  double resync_spread_m = 3.0; // ... all lie this close to their mean
  size_t still_window = 600; // fixes averaged while standing still
};

class Filter {
public:
  enum class Result { First, Accepted, Rejected, Resynced };

  explicit Filter(FilterConfig cfg = {}) : cfg_(cfg) {}

  /* One raw fix. t: seconds, monotonic. moved_m: the most the rover can have
     moved since the previous call (>= 0). */
  Result update(double lat, double lon, double t, double moved_m) {
    if (!valid_) {
      org_lat_ = lat;
      org_lon_ = lon;
      cos_lat_ = std::cos(lat * kDeg);
      est_e_ = est_n_ = 0.0;
      last_t_ = t;
      valid_ = true;
      still_.assign(1, {0.0, 0.0});
      raw_.assign(1, {0.0, 0.0});
      rejected_.clear();
      return Result::First;
    }
    double ze, zn;
    toLocal(lat, lon, ze, zn);
    const double dt = std::max(0.0, t - last_t_);
    last_t_ = t;
    moved_m = std::max(0.0, moved_m);

    const bool still = moved_m < cfg_.still_m;
    if (still) {
      raw_.push_back({ze, zn});
      if (raw_.size() > cfg_.still_window)
        raw_.pop_front();
    } else {
      raw_.clear();
      raw_.push_back({ze, zn});
    }

    const double off = std::hypot(ze - est_e_, zn - est_n_);
    if (off > moved_m + cfg_.glitch_m) {
      rejected_.push_back({ze, zn});
      if (rejected_.size() > static_cast<size_t>(cfg_.resync_after))
        rejected_.pop_front();
      if (rejected_.size() < static_cast<size_t>(cfg_.resync_after) ||
          spread(rejected_) > cfg_.resync_spread_m)
        return Result::Rejected;
      centre(rejected_, est_e_, est_n_);
      still_.assign(rejected_.begin(), rejected_.end());
      rejected_.clear();
      return Result::Resynced;
    }
    rejected_.clear();

    /* Where the estimate is pulled to: the newest fix while moving, the
       mean of every fix since stopping while still. */
    double te = ze, tn = zn;
    if (still) {
      still_.push_back({ze, zn});
      if (still_.size() > cfg_.still_window)
        still_.pop_front();
      centre(still_, te, tn);
    } else {
      still_.clear();
      still_.push_back({ze, zn});
    }

    const double cap = moved_m + cfg_.creep_mps * dt;
    double de = te - est_e_, dn = tn - est_n_;
    const double d = std::hypot(de, dn);
    if (d > cap && d > 0.0) {
      de *= cap / d;
      dn *= cap / d;
    }
    est_e_ += de;
    est_n_ += dn;
    return Result::Accepted;
  }

  bool valid() const { return valid_; }
  double lat() const { return org_lat_ + est_n_ / kR / kDeg; }
  double lon() const {
    return org_lon_ + est_e_ / (kR * cos_lat_) / kDeg;
  }

  /* Fixes averaged since the rover last stood still. */
  size_t stillFixes() const { return still_.size(); }
  /* How far the raw fixes since the rover stopped -- rejected ones too --
     wander: the largest distance of any from their mean, m. -1 until there
     are min_fixes of them. */
  double stillWander(size_t min_fixes = 10) const {
    return raw_.size() < min_fixes ? -1.0 : spread(raw_);
  }

private:
  static constexpr double kR = 6378137.0; // EARTH_RADIUS in mario.cpp
  static constexpr double kDeg = M_PI / 180.0;
  struct EN {
    double e, n;
  };

  void toLocal(double lat, double lon, double &e, double &n) const {
    e = (lon - org_lon_) * kDeg * cos_lat_ * kR;
    n = (lat - org_lat_) * kDeg * kR;
  }
  static void centre(const std::deque<EN> &pts, double &e, double &n) {
    e = n = 0.0;
    for (const auto &p : pts) {
      e += p.e;
      n += p.n;
    }
    e /= static_cast<double>(pts.size());
    n /= static_cast<double>(pts.size());
  }
  static double spread(const std::deque<EN> &pts) {
    double me, mn;
    centre(pts, me, mn);
    double worst = 0.0;
    for (const auto &p : pts)
      worst = std::max(worst, std::hypot(p.e - me, p.n - mn));
    return worst;
  }

  FilterConfig cfg_;
  bool valid_ = false;
  double org_lat_ = 0, org_lon_ = 0, cos_lat_ = 1;
  double est_e_ = 0, est_n_ = 0;
  double last_t_ = 0;
  std::deque<EN> still_;    // accepted fixes since stopping: the target
  std::deque<EN> raw_;      // every fix since stopping: the wander
  std::deque<EN> rejected_; // the current run of rejected fixes
};

} // namespace gps
