// Replays the PRS2 OpenRocket simulation (prs2_openrocket.csv, exported from
// Mechanical/prs-2.ork) through the firmware's flight detector (src/flight.h)
// with simulated sensor noise, motor vibration, ejection pressure spike, and
// a few failure cases. Runs on your computer, not the rocket:
//
//   cd Programming/RP2040/sim
//   c++ -std=c++17 -O2 -I../src -I../../shared flight_sim.cpp -o flight_sim && ./flight_sim
//
// Exits non-zero if any scenario detects the wrong sequence of phases.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "flight.h"

struct Row { double t, alt, vvel, vacc, thrust, drag, mass; };
static std::vector<Row> sim;

static bool loadCsv(const char* path) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  char line[512];
  fgets(line, sizeof line, f);  // header
  // Time,Altitude,Vertical_velocity,Vertical_acceleration,Total_acceleration,Thrust,Air_pressure,Zenith,Drag_force,Mass
  while (fgets(line, sizeof line, f)) {
    double v[10];
    if (sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
               &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9]) == 10) {
      sim.push_back({v[0], v[1], v[2], v[3], v[5], v[8], v[9]});
    }
  }
  fclose(f);
  return !sim.empty();
}

static Row at(double t) {
  if (t <= sim.front().t) return sim.front();
  if (t >= sim.back().t) return sim.back();
  size_t lo = 0, hi = sim.size() - 1;
  while (hi - lo > 1) { size_t m = (lo + hi) / 2; (sim[m].t <= t ? lo : hi) = m; }
  const Row &a = sim[lo], &b = sim[hi];
  double k = (t - a.t) / (b.t - a.t);
  auto L = [k](double x, double y) { return x + (y - x) * k; };
  return {t, L(a.alt, b.alt), L(a.vvel, b.vvel), L(a.vacc, b.vacc), L(a.thrust, b.thrust), L(a.drag, b.drag), L(a.mass, b.mass)};
}

struct Scenario {
  const char* name;
  bool imuDead = false;
  bool baroDead = false;
  bool noChuteShock = false;
  double rebootAt = -1;        // simulate watchdog reboot + warm restore at this flight time
  bool padBumpOnly = false;    // 200ms of 5g on the pad, no real launch
  std::vector<uint8_t> expect;
};

static const char* phaseName(uint8_t p) {
  static const char* n[] = {"IDLE", "ARMED", "BOOST", "COAST", "DESCENT", "CHUTE", "LANDED"};
  return p < 7 ? n[p] : "?";
}
static const char* reasonName(uint8_t r) {
  static const char* n[] = {"accel", "baro", "timeout", "command", "abort"};
  return r < 5 ? n[r] : "?";
}

static bool run(const Scenario& sc) {
  std::mt19937 rng(1234);
  std::normal_distribution<float> n01(0.0f, 1.0f);
  const float G = Flight::G;
  const double ejectT = 12.30, landT = sim.back().t;

  Flight::Detector det;
  const uint32_t padMs = 5000;   // armed on the pad this long before ignition
  uint32_t now = 1000;
  det.arm(now);

  std::vector<Telemetry::EventData> got;
  printf("\n=== %s ===\n", sc.name);

  // body axis = sensor +Y, mounted with a slight tilt to prove axis learning works
  const float tilt = 0.15f;
  bool rebooted = false;
  const uint32_t endMs = padMs + static_cast<uint32_t>((sc.padBumpOnly ? 10.0 : landT + 15.0) * 1000);

  for (uint32_t ms = 0; ms <= endMs; ms += 10, now += 10) {
    double t = (static_cast<double>(ms) - padMs) / 1000.0;  // flight time (negative = on pad)
    if (sc.padBumpOnly) t = -1.0;

    float fAxial;   // specific force along body axis, m/s^2
    float fSide = 0.0f;
    float gyro = 2.0f + std::fabs(n01(rng));
    float alt = 0.0f;

    if (t < 0.0) {
      fAxial = G;
      if (sc.padBumpOnly && ms >= 2000 && ms < 2200) fAxial = 5.0f * G;
    } else if (t < ejectT) {
      Row r = at(t);
      fAxial = static_cast<float>((r.thrust - r.drag) / r.mass);
      if (r.thrust > 0.0) { fAxial += 1.5f * G * n01(rng); fSide = 0.8f * G * n01(rng); }  // motor vibration
      gyro = 20.0f + 10.0f * std::fabs(n01(rng));
      alt = static_cast<float>(r.alt);
    } else if (t < landT) {
      Row r = at(t);
      float mag = static_cast<float>(r.vacc) + G;     // specific force under canopy ~1 g
      double sw = std::sin(t * 2.0);                  // swinging under the chute
      fAxial = mag * static_cast<float>(std::cos(sw * 0.6));
      fSide = mag * static_cast<float>(std::sin(sw * 0.6));
      gyro = 40.0f * static_cast<float>(std::fabs(std::cos(t * 2.0))) + 5.0f;
      if (!sc.noChuteShock && t < ejectT + 0.03) fAxial = 9.0f * G;  // deployment shock
      alt = static_cast<float>(r.alt);
      if (t < ejectT + 0.2) alt -= 8.0f;               // ejection overpressure spike
    } else {
      fAxial = G;
      if (t < landT + 0.03) fAxial = 5.0f * G;         // ground hit
      gyro = 0.5f;
      alt = 0.0f;
    }

    fAxial += 0.02f * G * n01(rng);
    float ax = fSide, ay = fAxial * std::cos(tilt), az = fAxial * std::sin(tilt);

    if (sc.rebootAt >= 0 && !rebooted && t >= sc.rebootAt) {
      // Watchdog reboot: everything in RAM is gone except what main.cpp keeps
      // in the watchdog scratch registers (phase + flight time).
      rebooted = true;
      auto ph = det.phase();
      uint32_t ft = det.flightTimeMs(now);
      det = Flight::Detector();
      now += 400;  // reboot + re-init time
      det.restore(ph, ft, now);
      printf("  -- reboot at T+%.2fs, restored phase %s\n", t, phaseName(ph));
    }

    if (!sc.imuDead) det.imuSample(now, ax, ay, az, gyro);
    if (!sc.baroDead && ms % 40 == 0) det.baroSample(now, alt + 0.25f * n01(rng));
    det.update(now);

    Telemetry::EventData e;
    while (det.takeEvent(e)) {
      got.push_back(e);
      printf("  T%+7.2fs  %-8s (%-7s) alt %6.1f m  max %6.1f m  v %+6.1f m/s  peak %4.1f g\n",
             t, phaseName(e.phase), reasonName(e.reason), e.altitude_dm / 10.0,
             e.max_altitude_dm / 10.0, e.vspeed_dms / 10.0, e.peak_accel_cg / 100.0);
    }
  }

  bool ok = got.size() == sc.expect.size() + 1;  // +1 for the initial ARMED
  for (size_t i = 0; ok && i < sc.expect.size(); i++) ok = got[i + 1].phase == sc.expect[i];
  printf("  %s\n", ok ? "PASS" : "FAIL (unexpected phase sequence)");
  return ok;
}

int main(int argc, char** argv) {
  const char* path = argc > 1 ? argv[1] : "prs2_openrocket.csv";
  if (!loadCsv(path)) { fprintf(stderr, "can't read %s\n", path); return 2; }

  using namespace Telemetry;
  const std::vector<uint8_t> full = {PHASE_BOOST, PHASE_COAST, PHASE_DESCENT, PHASE_CHUTE, PHASE_LANDED};

  std::vector<Scenario> s;
  s.push_back({"nominal flight", false, false, false, -1, false, full});
  s.push_back({"barometer failed (IMU only)", false, true, false, -1, false, full});
  s.push_back({"IMU failed (baro only)", true, false, false, -1, false,
               {PHASE_BOOST, PHASE_COAST, PHASE_DESCENT, PHASE_CHUTE, PHASE_LANDED}});
  s.push_back({"chute shock missed (baro backup)", false, false, true, -1, false, full});
  s.push_back({"watchdog reboot during boost", false, false, false, 1.0, false,
               {PHASE_BOOST, PHASE_DESCENT, PHASE_CHUTE, PHASE_LANDED}});
  s.push_back({"watchdog reboot under chute", false, false, false, 40.0, false, full});
  s.push_back({"5 g bump on the pad", false, false, false, -1, true, {PHASE_BOOST, PHASE_ARMED}});

  int fails = 0;
  for (auto& sc : s) fails += run(sc) ? 0 : 1;
  printf("\n%d/%zu scenarios passed\n", static_cast<int>(s.size()) - fails, s.size());
  return fails ? 1 : 0;
}
