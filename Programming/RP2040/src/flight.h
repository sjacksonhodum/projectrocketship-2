#ifndef FLIGHT_H
#define FLIGHT_H

// Flight-phase detector. Pure C++ (no Arduino calls) so it can be compiled and
// tested on a PC - see RP2040/sim/flight_sim.cpp, which replays the PRS2
// OpenRocket simulation through it.
//
//   IDLE --arm--> ARMED --launch--> BOOST --burnout--> COAST --apogee--> DESCENT
//        --chute--> CHUTE --ground hit--> LANDED
//
// Primary detectors (accelerometer, as requested):
//   launch   |a| >= 3 g held for 100 ms
//   burnout  thrust axis acceleration goes negative (drag deceleration) for 60 ms
//   apogee   barometric vertical speed crosses zero (rocket stops climbing),
//            IMU-integrated velocity used if the barometer has failed
//   chute    deployment shock: 2+ samples >= 3 g within 100 ms after apogee
//   landed   ground-hit shock, then the rocket lies still (~1 g, no rotation,
//            altitude not changing)
// Every step also has a barometer and/or timer backup so a missed shock never
// leaves the state machine stuck.
//
// Input units: acceleration in m/s^2 (specific force, as the IMU reports it),
// gyro magnitude in deg/s, altitude in metres AGL, time in ms.

#include <math.h>
#include <stdint.h>
#include "packet.h"

namespace Flight {

using Telemetry::FlightPhase;

constexpr float G = 9.80665f;

// ---- tuning --------------------------------------------------------------
constexpr float    LAUNCH_G              = 3.0f;
constexpr uint32_t LAUNCH_HOLD_MS        = 100;
constexpr float    LAUNCH_BARO_ALT_M     = 30.0f;    // backup if IMU is dead
constexpr float    LAUNCH_BARO_VEL_MS    = 15.0f;

constexpr uint32_t MIN_BOOST_MS          = 150;
constexpr float    BURNOUT_AXIAL_G       = -0.05f;   // smoothed thrust-axis accel below this = no thrust
constexpr uint32_t BURNOUT_HOLD_MS       = 60;
constexpr uint32_t MAX_BOOST_MS          = 8000;

constexpr uint32_t MIN_FLIGHT_FOR_APOGEE_MS = 1000;
constexpr uint8_t  APOGEE_NEG_SAMPLES    = 3;        // consecutive baro samples with vspeed < 0
constexpr float    APOGEE_DROP_M         = 5.0f;     // or this far below max altitude
constexpr uint32_t MAX_COAST_MS          = 30000;

constexpr float    SHOCK_G               = 3.0f;
constexpr uint8_t  SHOCK_SAMPLES         = 2;
constexpr uint32_t SHOCK_WINDOW_MS       = 100;
constexpr uint32_t CHUTE_IN_COAST_AFTER_MS = 500;    // early ejection: shock this long after burnout
constexpr float    CHUTE_BARO_SPEED_MS   = 10.0f;    // backup: descending slower than this = under canopy
constexpr uint32_t CHUTE_BARO_GUARD_MS   = 3000;
constexpr uint32_t CHUTE_BARO_HOLD_MS    = 1500;

constexpr float    STILL_LOW_G           = 0.85f;
constexpr float    STILL_HIGH_G          = 1.15f;
constexpr float    STILL_GYRO_DPS        = 25.0f;
constexpr float    LAND_SHOCK_G          = 2.0f;
constexpr uint32_t LAND_SHOCK_RECENT_MS  = 5000;
constexpr uint32_t LAND_STILL_AFTER_SHOCK_MS = 1000;
constexpr uint32_t LAND_STILL_BARO_MS    = 3000;
constexpr uint32_t LAND_STILL_NOBARO_MS  = 10000;
constexpr float    LAND_NOIMU_BAND_M     = 2.0f;     // IMU dead: altitude stays within this band...
constexpr uint32_t LAND_NOIMU_MS         = 5000;     // ...for this long = landed
constexpr float    LAND_SPEED_MS         = 1.5f;
constexpr uint32_t MAX_FLIGHT_MS         = 20UL * 60UL * 1000UL;

constexpr uint32_t ABORT_CHECK_MS        = 3000;     // false launch: no climb after this long
constexpr float    ABORT_MIN_ALT_M       = 5.0f;
constexpr uint32_t ABORT_STILL_MS        = 2000;     // baro dead: lying still = not flying
constexpr uint32_t RESTORE_SHOCK_BLOCK_MS = 3000;    // after a reboot in BOOST, motor may still be burning

constexpr float    BARO_ALPHA            = 0.30f;    // alpha-beta altitude/velocity filter
constexpr float    BARO_BETA             = 0.05f;
constexpr uint32_t BARO_STALE_MS         = 500;
constexpr uint8_t  BARO_SETTLE_SAMPLES   = 10;

class Detector {
 public:
  // ---- commands ----
  void arm(uint32_t now) {
    if (phase_ == Telemetry::PHASE_IDLE || phase_ == Telemetry::PHASE_LANDED) {
      resetFlight();
      setPhase(Telemetry::PHASE_ARMED, Telemetry::REASON_COMMAND, now);
    }
  }

  void disarm(uint32_t now) {
    if (!inFlight()) {
      setPhase(Telemetry::PHASE_IDLE, Telemetry::REASON_COMMAND, now);
    }
  }

  // After a watchdog reboot mid-flight: resume without re-detecting launch.
  void restore(FlightPhase phase, uint32_t flightTimeMs, uint32_t now) {
    resetFlight();
    restored_ = phase > Telemetry::PHASE_ARMED;  // a resumed ARMED still gets full launch checks
    launchMs_ = now - flightTimeMs;
    // Thrust axis is unknown after a reboot, so burnout can't be detected -
    // treat BOOST as COAST; apogee/chute/landing detectors don't need it.
    if (phase == Telemetry::PHASE_BOOST) phase = Telemetry::PHASE_COAST;
    phase_ = phase;
    phaseStartMs_ = now;
    coastShockOkMs_ = now + RESTORE_SHOCK_BLOCK_MS;
  }

  // Ground reference changed (baro re-zeroed): restart the altitude filter.
  void resetBaro() { baroInit_ = false; }

  // ---- sensor inputs ----
  void imuSample(uint32_t now, float ax, float ay, float az, float gyroDps) {
    float mag = sqrtf(ax * ax + ay * ay + az * az) / G;
    lastAccelG_ = mag;
    lastGyroDps_ = gyroDps;
    imuSeenMs_ = now;
    imuEverSeen_ = true;

    float dt = (lastImuMs_ == 0) ? 0.0f : (now - lastImuMs_) / 1000.0f;
    lastImuMs_ = now;
    if (dt > 0.1f) dt = 0.0f;

    if (phase_ == Telemetry::PHASE_ARMED) {
      // Learn which way is "up" (gravity reaction) while sitting on the pad.
      const float k = 0.02f;
      upX_ += (ax - upX_) * k;
      upY_ += (ay - upY_) * k;
      upZ_ += (az - upZ_) * k;
    }

    float upNorm = sqrtf(upX_ * upX_ + upY_ * upY_ + upZ_ * upZ_);
    float axial = (upNorm > 1.0f) ? (ax * upX_ + ay * upY_ + az * upZ_) / upNorm / G : 0.0f;
    axialG_ += (axial - axialG_) * 0.3f;

    if (inFlight()) {
      if (mag > peakAccelG_) peakAccelG_ = mag;
      // Accel-only vertical speed, used for apogee only if the baro is dead.
      if (vImuValid_ && dt > 0.0f) vImu_ += (axial - 1.0f) * G * dt;
    }

    switch (phase_) {
      case Telemetry::PHASE_ARMED:
        if (mag >= LAUNCH_G) {
          if (launchCandidateMs_ == 0) launchCandidateMs_ = now;
          if (now - launchCandidateMs_ >= LAUNCH_HOLD_MS) {
            launchMs_ = launchCandidateMs_;
            vImu_ = 0.0f;
            vImuValid_ = upNorm > 0.5f * G;
            setPhase(Telemetry::PHASE_BOOST, Telemetry::REASON_ACCEL, now);
          }
        } else {
          launchCandidateMs_ = 0;
        }
        break;

      case Telemetry::PHASE_BOOST:
        if (now - phaseStartMs_ >= MIN_BOOST_MS && upNorm > 1.0f && axialG_ < BURNOUT_AXIAL_G) {
          if (burnoutCandidateMs_ == 0) burnoutCandidateMs_ = now;
          if (now - burnoutCandidateMs_ >= BURNOUT_HOLD_MS) {
            coastShockOkMs_ = now + CHUTE_IN_COAST_AFTER_MS;
            setPhase(Telemetry::PHASE_COAST, Telemetry::REASON_ACCEL, now);
          }
        } else {
          burnoutCandidateMs_ = 0;
        }
        break;

      case Telemetry::PHASE_COAST:
        if (static_cast<int32_t>(now - coastShockOkMs_) >= 0 && shockDetected(now, mag)) {
          // Ejection before we saw apogee (short motor delay): log both.
          setPhase(Telemetry::PHASE_DESCENT, Telemetry::REASON_ACCEL, now);
          setPhase(Telemetry::PHASE_CHUTE, Telemetry::REASON_ACCEL, now);
        }
        break;

      case Telemetry::PHASE_DESCENT:
        if (shockDetected(now, mag)) {
          setPhase(Telemetry::PHASE_CHUTE, Telemetry::REASON_ACCEL, now);
        }
        break;

      case Telemetry::PHASE_CHUTE:
        if (mag >= LAND_SHOCK_G) lastLandShockMs_ = now;
        break;

      default:
        break;
    }

    bool still = mag >= STILL_LOW_G && mag <= STILL_HIGH_G && gyroDps <= STILL_GYRO_DPS;
    if (!still) {
      stillSinceMs_ = 0;
    } else if (stillSinceMs_ == 0) {
      stillSinceMs_ = now;
    }
  }

  void baroSample(uint32_t now, float altM) {
    if (!baroInit_ || now - lastBaroMs_ > BARO_STALE_MS) {
      alt_ = altM;
      vel_ = 0.0f;
      baroInit_ = true;
      baroSamples_ = 0;
      lastBaroMs_ = now;
      return;
    }
    float dt = (now - lastBaroMs_) / 1000.0f;
    if (dt <= 0.0f) return;
    lastBaroMs_ = now;

    alt_ += vel_ * dt;
    float r = altM - alt_;
    alt_ += BARO_ALPHA * r;
    vel_ += BARO_BETA * r / dt;
    if (baroSamples_ < 255) baroSamples_++;

    if (inFlight() && baroSettled() && alt_ > maxAlt_) maxAlt_ = alt_;

    if ((phase_ == Telemetry::PHASE_BOOST || phase_ == Telemetry::PHASE_COAST) && baroSettled()) {
      negVelSamples_ = (vel_ < 0.0f) ? static_cast<uint8_t>(negVelSamples_ + 1) : 0;
    }
  }

  // Call every loop: timers and barometer-driven transitions.
  void update(uint32_t now) {
    bool baroOk = baroValid(now);
    uint32_t tFlight = flightTimeMs(now);
    uint32_t tPhase = now - phaseStartMs_;

    switch (phase_) {
      case Telemetry::PHASE_ARMED:
        if (!imuValid(now) && baroOk && baroSettled() && alt_ > LAUNCH_BARO_ALT_M && vel_ > LAUNCH_BARO_VEL_MS) {
          launchMs_ = now;
          vImuValid_ = false;
          setPhase(Telemetry::PHASE_BOOST, Telemetry::REASON_BARO, now);
        }
        break;

      case Telemetry::PHASE_BOOST:
      case Telemetry::PHASE_COAST: {
        bool noClimb = baroOk ? (baroSettled() && maxAlt_ < ABORT_MIN_ALT_M)
                              : (stillSinceMs_ != 0 && now - stillSinceMs_ >= ABORT_STILL_MS);
        if (!restored_ && tFlight >= ABORT_CHECK_MS && noClimb) {
          // Bumped on the pad, not a launch.
          resetFlight();
          setPhase(Telemetry::PHASE_ARMED, Telemetry::REASON_ABORT, now);
          break;
        }
        if (phase_ == Telemetry::PHASE_BOOST && tPhase >= MAX_BOOST_MS) {
          coastShockOkMs_ = now;
          setPhase(Telemetry::PHASE_COAST, Telemetry::REASON_TIMEOUT, now);
          break;
        }
        if (tFlight < MIN_FLIGHT_FOR_APOGEE_MS) break;

        bool apogee = false;
        uint8_t reason = Telemetry::REASON_BARO;
        if (baroOk && baroSettled()) {
          bool climbed = restored_ || maxAlt_ >= ABORT_MIN_ALT_M;
          apogee = climbed && (negVelSamples_ >= APOGEE_NEG_SAMPLES || (maxAlt_ - alt_) >= APOGEE_DROP_M);
        } else if (vImuValid_ && imuValid(now)) {
          apogee = vImu_ <= 0.0f;
          reason = Telemetry::REASON_ACCEL;
        }
        if (phase_ == Telemetry::PHASE_COAST && tPhase >= MAX_COAST_MS) {
          apogee = true;
          reason = Telemetry::REASON_TIMEOUT;
        }
        if (apogee) {
          if (phase_ == Telemetry::PHASE_BOOST) {
            coastShockOkMs_ = now;
            setPhase(Telemetry::PHASE_COAST, reason, now);
          }
          setPhase(Telemetry::PHASE_DESCENT, reason, now);
        }
        break;
      }

      case Telemetry::PHASE_DESCENT:
        if (baroOk && baroSettled() && tPhase >= CHUTE_BARO_GUARD_MS && fabsf(vel_) < CHUTE_BARO_SPEED_MS) {
          if (slowSinceMs_ == 0) slowSinceMs_ = now;
          if (now - slowSinceMs_ >= CHUTE_BARO_HOLD_MS) {
            setPhase(Telemetry::PHASE_CHUTE, Telemetry::REASON_BARO, now);
            break;
          }
        } else {
          slowSinceMs_ = 0;
        }
        checkLanded(now, baroOk);
        break;

      case Telemetry::PHASE_CHUTE:
        checkLanded(now, baroOk);
        break;

      default:
        break;
    }

    if (inFlight() && tFlight >= MAX_FLIGHT_MS) {
      setPhase(Telemetry::PHASE_LANDED, Telemetry::REASON_TIMEOUT, now);
    }
  }

  // ---- outputs ----
  bool takeEvent(Telemetry::EventData& out) {
    if (evCount_ == 0) return false;
    out = events_[evHead_];
    evHead_ = (evHead_ + 1) % EV_QUEUE;
    evCount_--;
    return true;
  }

  FlightPhase phase() const { return phase_; }
  bool inFlight() const {
    return phase_ >= Telemetry::PHASE_BOOST && phase_ <= Telemetry::PHASE_CHUTE;
  }
  bool armedOrFlying() const {
    return phase_ >= Telemetry::PHASE_ARMED && phase_ <= Telemetry::PHASE_CHUTE;
  }
  uint32_t flightTimeMs(uint32_t now) const {
    return (phase_ >= Telemetry::PHASE_BOOST && launchMs_ != 0) ? now - launchMs_ : 0;
  }
  uint32_t phaseTimeMs(uint32_t now) const { return now - phaseStartMs_; }
  float altitude() const { return alt_; }
  float vspeed() const { return vel_; }
  float maxAltitude() const { return maxAlt_; }
  float peakAccelG() const { return peakAccelG_; }
  bool baroValid(uint32_t now) const { return baroInit_ && now - lastBaroMs_ <= BARO_STALE_MS; }

 private:
  static constexpr uint8_t EV_QUEUE = 6;

  bool imuValid(uint32_t now) const { return imuEverSeen_ && now - imuSeenMs_ <= 200; }
  bool baroSettled() const { return baroSamples_ >= BARO_SETTLE_SAMPLES; }

  bool shockDetected(uint32_t now, float mag) {
    if (shockCount_ > 0 && now - shockStartMs_ > SHOCK_WINDOW_MS) shockCount_ = 0;
    if (mag >= SHOCK_G) {
      if (shockCount_ == 0) shockStartMs_ = now;
      shockCount_++;
    }
    return shockCount_ >= SHOCK_SAMPLES;
  }

  void checkLanded(uint32_t now, bool baroOk) {
    if (!imuValid(now)) {
      // No accelerometer: landed once the altitude has stopped changing.
      if (!baroOk || !baroSettled()) return;
      if (baroStillSinceMs_ == 0 || fabsf(alt_ - baroStillRefM_) > LAND_NOIMU_BAND_M) {
        baroStillSinceMs_ = now;
        baroStillRefM_ = alt_;
      } else if (now - baroStillSinceMs_ >= LAND_NOIMU_MS) {
        setPhase(Telemetry::PHASE_LANDED, Telemetry::REASON_BARO, now);
      }
      return;
    }
    if (lastAccelG_ >= LAND_SHOCK_G) lastLandShockMs_ = now;
    if (stillSinceMs_ == 0) return;
    uint32_t still = now - stillSinceMs_;
    bool slow = !baroOk || !baroSettled() || fabsf(vel_) < LAND_SPEED_MS;
    bool recentShock = lastLandShockMs_ != 0 && now - lastLandShockMs_ <= LAND_SHOCK_RECENT_MS;

    if (recentShock && slow && still >= LAND_STILL_AFTER_SHOCK_MS) {
      setPhase(Telemetry::PHASE_LANDED, Telemetry::REASON_ACCEL, now);
    } else if (baroOk && baroSettled() && slow && still >= LAND_STILL_BARO_MS) {
      setPhase(Telemetry::PHASE_LANDED, Telemetry::REASON_BARO, now);
    } else if (!baroOk && still >= LAND_STILL_NOBARO_MS) {
      setPhase(Telemetry::PHASE_LANDED, Telemetry::REASON_ACCEL, now);
    }
  }

  void resetFlight() {
    launchMs_ = 0;
    maxAlt_ = 0.0f;
    peakAccelG_ = 0.0f;
    launchCandidateMs_ = 0;
    burnoutCandidateMs_ = 0;
    negVelSamples_ = 0;
    shockCount_ = 0;
    slowSinceMs_ = 0;
    baroStillSinceMs_ = 0;
    lastLandShockMs_ = 0;
    coastShockOkMs_ = 0;
    vImu_ = 0.0f;
    vImuValid_ = false;
    restored_ = false;
  }

  void setPhase(FlightPhase p, uint8_t reason, uint32_t now) {
    phase_ = p;
    phaseStartMs_ = now;
    shockCount_ = 0;
    slowSinceMs_ = 0;
    baroStillSinceMs_ = 0;
    stillSinceMs_ = 0;

    Telemetry::EventData e;
    e.phase = p;
    e.reason = reason;
    e.altitude_dm = clamp16(alt_ * 10.0f);
    e.max_altitude_dm = clamp16(maxAlt_ * 10.0f);
    float cg = peakAccelG_ * 100.0f;
    e.peak_accel_cg = static_cast<uint16_t>(cg < 0.0f ? 0.0f : (cg > 65535.0f ? 65535.0f : cg));
    e.vspeed_dms = clamp16(vel_ * 10.0f);
    uint32_t ds = flightTimeMs(now) / 100;
    e.flight_time_ds = static_cast<uint16_t>(ds > 0xFFFF ? 0xFFFF : ds);

    if (evCount_ == EV_QUEUE) {  // drop oldest rather than newest
      evHead_ = (evHead_ + 1) % EV_QUEUE;
      evCount_--;
    }
    events_[(evHead_ + evCount_) % EV_QUEUE] = e;
    evCount_++;
  }

  static int16_t clamp16(float v) {
    if (!(v == v)) return 0;  // NaN
    if (v > 32767.0f) return 32767;
    if (v < -32767.0f) return -32767;
    return static_cast<int16_t>(v);
  }

  FlightPhase phase_ = Telemetry::PHASE_IDLE;
  uint32_t phaseStartMs_ = 0;
  uint32_t launchMs_ = 0;
  uint32_t coastShockOkMs_ = 0;
  bool restored_ = false;

  // IMU
  float upX_ = 0.0f, upY_ = 0.0f, upZ_ = 0.0f;
  float axialG_ = 0.0f;
  float lastAccelG_ = 1.0f;
  float lastGyroDps_ = 0.0f;
  float peakAccelG_ = 0.0f;
  float vImu_ = 0.0f;
  bool vImuValid_ = false;
  uint32_t lastImuMs_ = 0;
  uint32_t imuSeenMs_ = 0;
  bool imuEverSeen_ = false;
  uint32_t launchCandidateMs_ = 0;
  uint32_t burnoutCandidateMs_ = 0;
  uint8_t shockCount_ = 0;
  uint32_t shockStartMs_ = 0;
  uint32_t stillSinceMs_ = 0;
  uint32_t lastLandShockMs_ = 0;

  // Baro
  bool baroInit_ = false;
  uint8_t baroSamples_ = 0;
  uint32_t lastBaroMs_ = 0;
  float alt_ = 0.0f;
  float vel_ = 0.0f;
  float maxAlt_ = 0.0f;
  uint8_t negVelSamples_ = 0;
  uint32_t slowSinceMs_ = 0;
  uint32_t baroStillSinceMs_ = 0;
  float baroStillRefM_ = 0.0f;

  // Events
  Telemetry::EventData events_[EV_QUEUE];
  uint8_t evHead_ = 0;
  uint8_t evCount_ = 0;
};

}  // namespace Flight

#endif
