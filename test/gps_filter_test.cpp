/* gps::Filter (include/gps_filter.hpp) against the GPS the rover actually
   had on 2026-12-04: standing still, fixes wandering ~0.7 m/s and 10-25 m in
   a few minutes. Plus driving, a single glitch, being carried, and a clean
   receiver. No hardware, no other library. */

#include <cmath>
#include <cstdio>
#include <random>

#include "gps_filter.hpp"

static int failures = 0;
static void check(bool ok, const char *what) {
  std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok)
    failures++;
}

/* Local metres <-> degrees around SRM KTR, where the rover was. */
static constexpr double kLat0 = 12.8212, kLon0 = 80.0383;
static constexpr double kR = 6378137.0, kDeg = M_PI / 180.0;
static double latOf(double n) { return kLat0 + n / kR / kDeg; }
static double lonOf(double e) {
  return kLon0 + e / (kR * std::cos(kLat0 * kDeg)) / kDeg;
}
static double eOf(double lon) {
  return (lon - kLon0) * kDeg * std::cos(kLat0 * kDeg) * kR;
}
static double nOf(double lat) { return (lat - kLat0) * kDeg * kR; }

int main() {
  std::mt19937 rng(42);

  std::printf("standing still, GPS drifting like 2026-12-04\n");
  {
    gps::Filter f;
    std::normal_distribution<double> step(0.0, 0.6);
    double ge = 0, gn = 0, worst = 0, raw_far = 0;
    for (int t = 0; t < 200; ++t) {
      f.update(latOf(gn), lonOf(ge), t, 0.0);
      worst = std::max(worst, std::hypot(eOf(f.lon()), nOf(f.lat())));
      raw_far = std::max(raw_far, std::hypot(ge, gn));
      ge += step(rng);
      gn += step(rng);
    }
    std::printf("    raw wandered up to %.1f m, estimate up to %.2f m, "
                "reported wander %.1f m\n",
                raw_far, worst, f.stillWander());
    check(raw_far > 8.0, "the simulated GPS really does wander (> 8 m)");
    check(worst <= 0.02 * 200 + 0.01,
          "estimate moves no faster than the creep (<= 4 m in 200 s)");
    check(f.stillWander() > 5.0, "wander is reported, so the team can see it");
  }

  std::printf("driving north at 0.5 m/s, GPS noise 1 m\n");
  {
    gps::Filter f;
    std::normal_distribution<double> noise(0.0, 1.0);
    double err = 0;
    for (int t = 0; t <= 60; ++t) {
      const double truth_n = 0.5 * t;
      f.update(latOf(truth_n + noise(rng)), lonOf(noise(rng)), t,
               t == 0 ? 0.0 : 0.5 * 1.2 + 0.05);
      err = std::hypot(eOf(f.lon()), nOf(f.lat()) - truth_n);
    }
    std::printf("    after 30 m, %.2f m off the true position\n", err);
    check(err < 3.0, "estimate follows a real drive (within 3 m after 30 m)");
  }

  std::printf("one glitch fix 50 m away while still\n");
  {
    gps::Filter f;
    for (int t = 0; t < 10; ++t)
      f.update(latOf(0), lonOf(0), t, 0.0);
    const auto r = f.update(latOf(50), lonOf(0), 10, 0.0);
    check(r == gps::Filter::Result::Rejected, "the glitch is rejected");
    check(std::fabs(nOf(f.lat())) < 0.01, "the estimate does not move");
  }

  std::printf("carried 100 m (fixes keep insisting)\n");
  {
    gps::Filter f;
    for (int t = 0; t < 10; ++t)
      f.update(latOf(0), lonOf(0), t, 0.0);
    gps::Filter::Result r{};
    for (int t = 10; t < 80; ++t)
      r = f.update(latOf(100), lonOf(0), t, 0.0);
    check(std::fabs(nOf(f.lat()) - 100.0) < 0.5,
          "resyncs to where the fixes are");
    check(r == gps::Filter::Result::Accepted, "and accepts fixes there again");
  }

  std::printf("drift parked 18 m away for 20 s, then back (2026-12-04)\n");
  {
    gps::Filter f;
    for (int t = 0; t < 40; ++t)
      f.update(latOf(0), lonOf(0), t, 0.0);
    for (int t = 40; t < 60; ++t)
      f.update(latOf(-18 + 0.1 * (t % 3)), lonOf(0), t, 0.0);
    for (int t = 60; t < 100; ++t)
      f.update(latOf(-2), lonOf(0), t, 0.0);
    check(std::fabs(nOf(f.lat())) < 2.0,
          "a 20 s excursion is not mistaken for the rover being carried");
  }

  std::printf("a clean receiver standing still\n");
  {
    gps::Filter f;
    std::normal_distribution<double> noise(0.0, 0.2);
    for (int t = 0; t < 60; ++t)
      f.update(latOf(noise(rng)), lonOf(noise(rng)), t, 0.0);
    std::printf("    reported wander %.2f m\n", f.stillWander());
    check(f.stillWander() < 1.0, "small wander for a good fix");
    check(std::hypot(eOf(f.lon()), nOf(f.lat())) < 0.3,
          "estimate sits on the true position");
  }

  std::printf("starting to drive clears the still window\n");
  {
    gps::Filter f;
    for (int t = 0; t < 20; ++t)
      f.update(latOf(0), lonOf(0), t, 0.0);
    f.update(latOf(0.6), lonOf(0), 20, 0.65);
    check(f.stillFixes() == 1, "moving restarts the stationary average");
    check(std::fabs(nOf(f.lat()) - 0.6) < 0.01,
          "and the estimate takes the move it was allowed");
  }

  std::printf("\n%s (%d failures)\n",
              failures ? "GPS FILTER CHECKS FAILED" : "ALL GPS FILTER CHECKS PASSED",
              failures);
  return failures ? 1 : 0;
}
