// Fireball FC - RP2040 rocket flight computer firmware.
//
// What it does
//   - Reads GPS (UBX NAV-PVT), IMU (LSM6DSO), barometer (MS5607), fuel gauge.
//   - Detects flight phases (src/flight.h): ARMED -> BOOST -> COAST -> DESCENT
//     -> CHUTE -> LANDED, and starts/stops the camera + flight log by itself.
//   - Sends telemetry over LoRa, logs to the external I2C EEPROM, and streams
//     the same packets over USB for the web app (Programming/ground_station_usepythontohost.html).
//
// Power
//   - IDLE (disarmed): 5V rail (sensor board + camera) OFF, 1 Hz telemetry,
//     LEDs dim, loop sleeps between 25 ms ticks.
//   - ARM from the web app: 5V on, sensors on, camera starts, launch detection on.
//   - In flight: LEDs and buzzer off, full-rate telemetry and logging.
//   - LANDED: camera + log stop after 10 s, 5V off after 4 min, slow telemetry
//     and a recovery beeper.
//
// No surprise reboots
//   - USB printing never blocks (a stalled serial monitor can't trip the watchdog).
//   - Every I2C transaction has a timeout; barometer reads are non-blocking.
//   - Commands that could hurt a flight (5V off, clear log, calibrate, disarm...)
//     are refused while flying.
//   - If the watchdog (or a brownout) does reset the chip mid-flight, it comes
//     back in the same flight phase with the same ground reference, keeps
//     logging and restarts the camera - it does not sit on the ground in IDLE.
//
// USB serial commands (115200): PING, STATUS, ARM, DISARM, RECORD, STOP, DUMP,
// CLEAR, CALIBRATE_IMU, CALIBRATE_BARO, 5VON, 5VOFF, MUTE, UNMUTE, DVRTEST,
// RAWON, RAWOFF, HELP, or "TX:<hex command packet>" (same as over the radio).

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_MAX1704X.h>
#include <RH_RF95.h>
#include "hardware/watchdog.h"

#include "packet.h"
#include "flight.h"

namespace T = Telemetry;

// ============================================================== pins
constexpr uint8_t PIN_GPIO1_HIGH = 1;
constexpr uint8_t PIN_LORA_SCK   = 2;
constexpr uint8_t PIN_LORA_MOSI  = 3;
constexpr uint8_t PIN_LORA_MISO  = 4;
constexpr uint8_t PIN_LORA_CS    = 6;
constexpr uint8_t PIN_LORA_INT   = 7;
constexpr uint8_t PIN_SDA        = 8;
constexpr uint8_t PIN_SCL        = 9;
constexpr uint8_t PIN_LORA_RST   = 10;
constexpr uint8_t PIN_LORA_EN    = 11;
constexpr uint8_t PIN_GPS_TX     = 12;
constexpr uint8_t PIN_GPS_RX     = 13;
constexpr uint8_t PIN_BUZZER     = 15;
constexpr uint8_t PIN_5V_EN      = 21;
constexpr uint8_t PIN_DVR        = 22;
constexpr uint8_t PIN_NEOPIXEL   = 25;

// ============================================================== settings
constexpr float    LORA_FREQ_MHZ   = 433.0f;
constexpr uint8_t  LORA_SF         = 8;
constexpr long     LORA_BW_HZ      = 250000;
constexpr uint8_t  LORA_CR_DENOM   = 5;
constexpr int8_t   LORA_TX_DBM     = 20;
constexpr uint32_t GPS_BAUD        = 115200;

constexpr uint32_t WATCHDOG_MS              = 2000;
constexpr uint32_t TICK_ACTIVE_MS           = 10;     // armed / flying: 100 Hz IMU
constexpr uint32_t TICK_IDLE_MS             = 25;     // idle / landed

constexpr bool     DVR_START_ON_ARM         = true;   // camera rolls from ARM, not launch (no missed first second)
constexpr uint32_t DVR_BOOT_MS              = 9000;   // camera boot time after 5V on before the button works (a press before this is ignored)
constexpr uint32_t DVR_PRESS_MS             = 1000;
constexpr uint32_t DVR_MIN_GAP_MS           = 1200;

constexpr uint32_t STOP_AFTER_LANDING_MS    = 10000;
constexpr uint32_t FIVE_V_OFF_AFTER_STOP_MS = 4UL * 60UL * 1000UL;
constexpr uint32_t BEACON_AFTER_LANDING_MS  = 30000;
constexpr uint32_t MAX_MANUAL_RECORD_MS     = 15UL * 60UL * 1000UL;

constexpr uint8_t  LED_COUNT                = 4;
constexpr uint8_t  LED_BRIGHTNESS           = 40;
constexpr uint8_t  BUZZER_VOLUME            = 10;
constexpr uint16_t BUZZER_FREQ_HZ           = 2000;

// Telemetry (radio) and log (EEPROM) intervals per phase, ms. 0 = off.
struct Rates { uint16_t fastTx, orientTx, statusTx, fastLog, orientLog, statusLog; };
const Rates RATES[7] = {
    /* IDLE    */ {1000, 2000, 2000,  100,  500, 2000},  // logs only if RECORD was sent
    /* ARMED   */ { 250, 1000, 2000,  100,  500, 2000},
    /* BOOST   */ { 125,  500, 2000,   50,  200, 2000},
    /* COAST   */ { 125,  500, 2000,   50,  200, 2000},
    /* DESCENT */ { 250, 1000, 2000,  200, 1000, 2000},
    /* CHUTE   */ { 250, 1000, 2000,  200, 1000, 2000},
    /* LANDED  */ {2000,    0, 5000, 1000,    0, 5000},
};

// ============================================================== devices / state
RH_RF95 rf95(PIN_LORA_CS, PIN_LORA_INT);
Adafruit_MAX17048 fuelGauge;
Adafruit_NeoPixel pixels(LED_COUNT, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
Flight::Detector flight;

struct State {
  // GPS
  double lat = 0, lon = 0;
  uint8_t sats = 0;
  bool gpsFix = false, gpsOK = false;
  uint32_t gpsUnixTime = 0;
  // IMU (m/s^2, rad/s)
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  bool imuOK = false;
  // baro
  uint32_t pressurePa = 101325;
  float groundPa = 0;           // 0 = capture on next reading
  bool baroOK = false;
  // power
  uint16_t batteryMV = 0;
  bool fuelGaugeOK = false;
  bool fiveV = false;
  // log
  bool flashOK = false, recording = false, logFull = false;
  uint32_t flashBytes = 0, flashErrors = 0;
  // radio
  bool loraOK = false;
  // misc
  bool muted = false, warmRestart = false;
} s;

bool rawStream = false;          // RAWON: echo every packet over USB as hex

// Breadcrumb: the last notable action, kept in EEPROM so it survives a power
// loss. Printed after every reset to show what the rocket was doing when it died.
enum Crumb : uint8_t { CR_BOOT = 1, CR_5V_ON, CR_5V_OFF, CR_ARM, CR_DISARM, CR_CAM_PRESS,
                       CR_REC_START, CR_REC_STOP, CR_PHASE = 0x10 };
void crumb(uint8_t ev);

// ============================================================== safe USB output
// Serial.write() can block up to 1 s when a host has the port open but isn't
// reading. Everything goes through here and is dropped instead of blocking.
bool usbWrite(const char* buf, size_t n) {
  if (!Serial || Serial.availableForWrite() < static_cast<int>(n)) return false;
  Serial.write(reinterpret_cast<const uint8_t*>(buf), n);
  return true;
}

// RAM copy of recent console lines, time-stamped. Replayed when a USB host
// connects (and on LOG), so boot messages printed before the laptop reopened
// the port aren't lost.
constexpr size_t CONSOLE_LOG_SIZE = 4096;
char consoleLog[CONSOLE_LOG_SIZE];
size_t consoleHead = 0;
bool consoleWrapped = false;

void consoleKeep(const char* line, size_t n) {
  char stamp[16];
  uint32_t ms = millis();
  int k = snprintf(stamp, sizeof stamp, "%lu.%03lu ", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
  for (int i = 0; i < k + static_cast<int>(n); i++) {
    consoleLog[consoleHead++] = i < k ? stamp[i] : line[i - k];
    if (consoleHead == CONSOLE_LOG_SIZE) { consoleHead = 0; consoleWrapped = true; }
  }
}

void logf(const char* fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf) - 1, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > static_cast<int>(sizeof(buf)) - 2) n = sizeof(buf) - 2;
  buf[n++] = '\n';
  usbWrite(buf, n);
  if (n > 2 && buf[0] == '#' && buf[1] == ' ') consoleKeep(buf + 2, n - 2);
}

// Prints the kept lines as "# [t s] message". Waits for USB room (max 300 ms).
void replayConsoleLog() {
  usbWrite("# ---- console since boot (seconds) ----\n", 41);
  size_t start = consoleWrapped ? consoleHead : 0;
  size_t len = consoleWrapped ? CONSOLE_LOG_SIZE : consoleHead;
  char line[176];
  size_t p = 2;
  line[0] = '#'; line[1] = ' ';
  uint32_t t0 = millis();
  bool skipPartial = consoleWrapped;  // the oldest line may be cut off
  for (size_t i = 0; i < len; i++) {
    char c = consoleLog[(start + i) % CONSOLE_LOG_SIZE];
    if (skipPartial) { if (c == '\n') skipPartial = false; continue; }
    if (p < sizeof(line) - 1) line[p++] = c;
    if (c != '\n') continue;
    while (!usbWrite(line, p)) {
      if (!Serial || millis() - t0 > 300) return;
      rp2040.wdt_reset();
    }
    p = 2;
  }
  usbWrite("# ---- end ----\n", 16);
}

// Hex line, e.g. "A5 5A 02 01 ...". wait=true is for DUMP: waits (feeding the
// watchdog) for room instead of dropping, and gives up after 500 ms.
bool printHex(const uint8_t* b, size_t len, bool wait = false) {
  static const char hex[] = "0123456789ABCDEF";
  char line[T::MAX_PACKET_SIZE * 3 + 2];
  if (len > T::MAX_PACKET_SIZE) len = T::MAX_PACKET_SIZE;
  size_t p = 0;
  for (size_t i = 0; i < len; i++) {
    line[p++] = hex[b[i] >> 4];
    line[p++] = hex[b[i] & 0x0F];
    line[p++] = ' ';
  }
  line[p++] = '\n';
  if (!wait) return usbWrite(line, p);
  uint32_t start = millis();
  while (!usbWrite(line, p)) {
    if (!Serial || millis() - start > 500) return false;
    rp2040.wdt_reset();
    delay(1);
  }
  return true;
}

// ============================================================== reboot persistence
// Watchdog scratch registers survive a watchdog/software reset (not a power
// loss). scratch[4..7] belong to the SDK/bootrom - only 0..3 are used here.
//   [0] last checkpoint (what was running when the watchdog fired)
//   [1] magic
//   [2] phase | flags | flight time (ds)
//   [3] ground pressure (float bits)
// Mixed with a hash of the build time so freshly flashed firmware never
// "resumes" state left behind by the previous build.
constexpr uint32_t fnv1a(const char* str, uint32_t h = 2166136261u) {
  return *str ? fnv1a(str + 1, (h ^ static_cast<uint8_t>(*str)) * 16777619u) : h;
}
constexpr uint32_t SCRATCH_MAGIC = 0x46425632u ^ fnv1a(__DATE__ __TIME__);

enum Checkpoint : uint32_t {
  CP_LOOP = 1, CP_COMMANDS, CP_GPS, CP_IMU, CP_BARO, CP_POWER, CP_FLIGHT,
  CP_RECORDING, CP_LOG_WRITE, CP_RADIO_TX, CP_RADIO_RX, CP_SENSOR_INIT, CP_UI, CP_DUMP
};

inline void checkpoint(Checkpoint cp) { watchdog_hw->scratch[0] = cp; }

constexpr uint8_t PF_RECORDING = 1 << 4, PF_5V = 1 << 5, PF_MUTED = 1 << 6, PF_DVR = 1 << 7;
bool dvrWanted = false;
bool dvrRecording = false;   // what we believe the camera is doing
bool logOnDvrConfirm = false;  // manual RECORD: log starts once the DVR light is confirmed blinking
bool dvrConfirmed = false;     // operator saw the light blinking since our last press

void persistToScratch(uint32_t now) {
  uint32_t ds = flight.flightTimeMs(now) / 100;
  if (ds > 0xFFFFFF) ds = 0xFFFFFF;
  uint32_t v = flight.phase() | (s.recording ? PF_RECORDING : 0) | (s.fiveV ? PF_5V : 0) |
               (s.muted ? PF_MUTED : 0) | (dvrWanted ? PF_DVR : 0) | (ds << 8);
  uint32_t g;
  memcpy(&g, &s.groundPa, sizeof g);
  watchdog_hw->scratch[2] = v;
  watchdog_hw->scratch[3] = g;
  watchdog_hw->scratch[1] = SCRATCH_MAGIC;
}

// ============================================================== GPS (u-blox UBX)
void processUBXByte(uint8_t b);
uint8_t ubxClass = 0, ubxId = 0;
uint8_t ubxPayload[92];
bool ubxFresh = false;
uint32_t ubxLastValidMs = 0, ubxBytes = 0, ubxValid = 0, ubxCkFail = 0, navPvtCount = 0;
bool ubxEverValid = false;

void sendUBX(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t a = 0, b = 0;
  auto ck = [&](uint8_t x) { a += x; b += a; Serial1.write(x); };
  Serial1.write(0xB5);
  Serial1.write(0x62);
  ck(cls); ck(id); ck(len & 0xFF); ck(len >> 8);
  for (uint16_t i = 0; i < len; i++) ck(payload[i]);
  Serial1.write(a);
  Serial1.write(b);
}

bool sendUBXConfig(const char* label, uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    sendUBX(cls, id, payload, len);
    uint32_t start = millis();
    while (millis() - start < 250) {
      while (Serial1.available() > 0) {
        processUBXByte(static_cast<uint8_t>(Serial1.read()));
        if (ubxFresh) {
          ubxFresh = false;
          if (ubxClass == 0x05 && ubxPayload[0] == cls && ubxPayload[1] == id) {
            if (ubxId == 0x01) return true;
          }
        }
      }
      delay(1);
    }
  }
  logf("# GPS config '%s' not acknowledged", label);
  return false;
}

void configureGPS() {
  const uint8_t rate10Hz[6] = {0x64, 0x00, 0x01, 0x00, 0x01, 0x00};
  sendUBXConfig("CFG-RATE 10Hz", 0x06, 0x08, rate10Hz, 6);
  for (uint8_t nmea = 0; nmea <= 5; nmea++) {   // GGA, GLL, GSA, GSV, RMC, VTG off
    const uint8_t p[3] = {0xF0, nmea, 0};
    sendUBXConfig("CFG-MSG NMEA off", 0x06, 0x01, p, 3);
  }
  const uint8_t pvt[3] = {0x01, 0x07, 1};
  sendUBXConfig("CFG-MSG NAV-PVT on", 0x06, 0x01, pvt, 3);
}

int32_t readI32LE(const uint8_t* b, uint16_t o) {
  return static_cast<int32_t>(T::readU32(b, o));
}

uint32_t civilToUnix(int y, unsigned m, unsigned d, unsigned hh, unsigned mm, unsigned ss) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  const int32_t days = era * 146097 + static_cast<int32_t>(doe) - 719468;
  return static_cast<uint32_t>(days) * 86400UL + hh * 3600UL + mm * 60UL + ss;
}

constexpr uint32_t GPS_MAX_HACC_MM = 50000;  // reject positions worse than 50 m
constexpr uint32_t GPS_FIX_HOLD_MS = 5000;   // ride through brief dropouts
uint32_t gpsFixMs = 0, gpsHAccM = 0;
uint8_t gpsFixType = 0;

void handleNavPvt(const uint8_t* p) {
  navPvtCount++;
  uint16_t year = static_cast<uint16_t>(p[4] | (p[5] << 8));
  if ((p[11] & 0x03) == 0x03 && year >= 2020 && year <= 2099) {
    s.gpsUnixTime = civilToUnix(year, p[6], p[7], p[8], p[9], p[10]);
  }
  // A usable position: 2D/3D (or GNSS+DR) fix with a sane accuracy estimate.
  // gnssFixOK alone lags the module's own fix by ~30 s and flickers near its
  // accuracy mask, so it isn't required. Short dropouts are held over below.
  uint8_t fixType = p[20];
  uint32_t hAccMm = static_cast<uint32_t>(readI32LE(p, 40));
  gpsFixType = fixType;
  gpsHAccM = hAccMm / 1000;
  bool fix = fixType >= 2 && fixType <= 4 && hAccMm <= GPS_MAX_HACC_MM;
  s.sats = p[23] <= 50 ? p[23] : 0;
  if (!fix) return;
  s.gpsFix = true;
  gpsFixMs = millis();
  double lat = readI32LE(p, 28) / 1.0e7;
  double lon = readI32LE(p, 24) / 1.0e7;
  if (lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0) {
    s.lat = lat;
    s.lon = lon;
  }
}

enum class UBX : uint8_t { SYNC1, SYNC2, CLASS, ID, LEN1, LEN2, PAYLOAD, CK_A, CK_B };
UBX ubxState = UBX::SYNC1;
uint16_t ubxLen = 0, ubxIdx = 0;
uint8_t ubxCkA = 0, ubxCkB = 0;

void processUBXByte(uint8_t b) {
  auto ck = [&](uint8_t x) { ubxCkA += x; ubxCkB += ubxCkA; };
  switch (ubxState) {
    case UBX::SYNC1: ubxState = (b == 0xB5) ? UBX::SYNC2 : UBX::SYNC1; break;
    case UBX::SYNC2: ubxState = (b == 0x62) ? UBX::CLASS : UBX::SYNC1; break;
    case UBX::CLASS: ubxClass = b; ubxCkA = 0; ubxCkB = 0; ck(b); ubxState = UBX::ID; break;
    case UBX::ID:    ubxId = b; ck(b); ubxState = UBX::LEN1; break;
    case UBX::LEN1:  ubxLen = b; ck(b); ubxState = UBX::LEN2; break;
    case UBX::LEN2:
      ubxLen |= static_cast<uint16_t>(b) << 8;
      ck(b);
      ubxIdx = 0;
      ubxState = ubxLen == 0 ? UBX::CK_A : UBX::PAYLOAD;
      break;
    case UBX::PAYLOAD:
      if (ubxIdx < sizeof(ubxPayload)) ubxPayload[ubxIdx] = b;
      ck(b);
      if (++ubxIdx >= ubxLen) ubxState = UBX::CK_A;
      break;
    case UBX::CK_A:
      if (b != ubxCkA) { ubxCkFail++; ubxState = UBX::SYNC1; break; }
      ubxState = UBX::CK_B;
      break;
    case UBX::CK_B:
      if (b == ubxCkB) {
        ubxEverValid = true;
        ubxLastValidMs = millis();
        ubxFresh = true;
        ubxValid++;
        if (ubxClass == 0x01 && ubxId == 0x07 && ubxLen == 92) handleNavPvt(ubxPayload);
      } else {
        ubxCkFail++;
      }
      ubxState = UBX::SYNC1;
      break;
  }
}

void updateGPS(uint32_t now) {
  int budget = 600;  // bounded per loop
  while (Serial1.available() > 0 && budget-- > 0) {
    ubxBytes++;
    processUBXByte(static_cast<uint8_t>(Serial1.read()));
  }
  // Signed: a message that completes during this loop has ubxLastValidMs > now,
  // and the unsigned difference wraps to ~49 days (reported as link lost).
  s.gpsOK = ubxEverValid && static_cast<int32_t>(now - ubxLastValidMs) < 5000;
  if (!s.gpsOK || static_cast<int32_t>(now - gpsFixMs) > static_cast<int32_t>(GPS_FIX_HOLD_MS)) s.gpsFix = false;
}

// ============================================================== IMU + orientation
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
uint32_t madgwickUpdates = 0;
constexpr float MADGWICK_BETA = 0.1f;

void madgwickUpdate(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  float n = ax * ax + ay * ay + az * az;
  if (n > 0.0f) {
    float r = 1.0f / sqrtf(n);
    ax *= r; ay *= r; az *= r;
    float _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3;
    float _4q0 = 4 * q0, _4q1 = 4 * q1, _4q2 = 4 * q2, _8q1 = 8 * q1, _8q2 = 8 * q2;
    float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay;
    float sn = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sn > 0.0f) {
      r = 1.0f / sqrtf(sn);
      qDot1 -= MADGWICK_BETA * s0 * r;
      qDot2 -= MADGWICK_BETA * s1 * r;
      qDot3 -= MADGWICK_BETA * s2 * r;
      qDot4 -= MADGWICK_BETA * s3 * r;
    }
  }
  q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;
  float qn = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
  if (!(qn > 1e-6f) || qn != qn) { q0 = 1; q1 = q2 = q3 = 0; return; }  // recover from NaN
  float r = 1.0f / sqrtf(qn);
  q0 *= r; q1 *= r; q2 *= r; q3 *= r;
  if (madgwickUpdates < 200) madgwickUpdates++;
}

float cal0 = 1, cal1 = 0, cal2 = 0, cal3 = 0;
bool imuCalibrated = false;

void calibrateIMUUpright() {
  cal0 = q0; cal1 = -q1; cal2 = -q2; cal3 = -q3;
  imuCalibrated = true;
}

void calibratedQuat(float& w, float& x, float& y, float& z) {
  if (!imuCalibrated) { w = q0; x = q1; y = q2; z = q3; return; }
  w = cal0 * q0 - cal1 * q1 - cal2 * q2 - cal3 * q3;
  x = cal0 * q1 + cal1 * q0 + cal2 * q3 - cal3 * q2;
  y = cal0 * q2 - cal1 * q3 + cal2 * q0 + cal3 * q1;
  z = cal0 * q3 + cal1 * q2 - cal2 * q1 + cal3 * q0;
}

// LSM6DSO, driven with raw register access. The Adafruit library ignores I2C
// errors (a failed read returns stack garbage as data) and its reset waits on
// the chip with no time limit, so a bus glitch could feed the flight detector
// junk or hang the loop into a watchdog reboot. Every transfer here is checked
// and bounded by the Wire timeout, so this is safe to run and re-run in flight.
constexpr uint8_t IMU_WHO_AM_I = 0x0F, IMU_ID = 0x6C;  // LSM6DSO (and DSOX)
constexpr uint8_t IMU_CTRL1_XL = 0x10, IMU_CTRL2_G = 0x11, IMU_CTRL3_C = 0x12, IMU_CTRL9_XL = 0x18;
constexpr uint8_t IMU_OUTX_L_G = 0x22;                  // gyro XYZ then accel XYZ, 12 bytes
// The board is fitted with an LSM6DSO32 (same ID and footprint as the LSM6DSO),
// measured on the bench: FS code 01 is +/-32 g there, 0.976 mg/LSB. A plain
// LSM6DSO would be +/-16 g, 0.488 mg/LSB, and the rest check below would flag it.
constexpr uint8_t IMU_XL_104HZ_FS01 = 0x44, IMU_G_104HZ_2000DPS = 0x4C;
constexpr float   IMU_ACC_MS2   = 0.976e-3f * 9.80665f;   // per LSB, LSM6DSO32 +/-32 g
constexpr float   IMU_GYRO_RADS = 70e-3f * 0.0174532925f; // per LSB at +/-2000 dps
constexpr uint8_t IMU_FAIL_READS  = 10;   // 100 ms of failed reads = lost
constexpr uint8_t IMU_STUCK_READS = 25;   // identical output this long = chip stopped sampling
constexpr uint32_t IMU_RETRY_MS   = 250;

uint8_t imuAddr = 0x6A;
uint8_t imuBadReads = 0, imuSameReads = 0;
uint8_t imuLastRaw[12];
uint32_t lastImuUs = 0, imuRetryMs = 0, imuAlertMs = 0;
float imuRestSum = 0.0f;
uint8_t imuRestN = 0;   // 255 = check done

bool imuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool imuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Finds the chip (SA0 low or high) and writes the full config, then reads it
// back. Also how a chip that browned out (and reset to power-down) is revived.
bool imuConfigure() {
  static const uint8_t addrs[2] = {0x6A, 0x6B};
  for (uint8_t a : addrs) {
    imuAddr = a;
    uint8_t id = 0, c1 = 0, c2 = 0;
    if (!imuRead(IMU_WHO_AM_I, &id, 1) || id != IMU_ID) continue;
    bool ok = imuWrite(IMU_CTRL3_C, 0x44) &&               // block data update + auto-increment
              imuWrite(IMU_CTRL9_XL, 0xE2) &&              // I3C off
              imuWrite(IMU_CTRL1_XL, IMU_XL_104HZ_FS01) &&
              imuWrite(IMU_CTRL2_G, IMU_G_104HZ_2000DPS) &&
              imuRead(IMU_CTRL1_XL, &c1, 1) && imuRead(IMU_CTRL2_G, &c2, 1);
    if (ok && c1 == IMU_XL_104HZ_FS01 && c2 == IMU_G_104HZ_2000DPS) {
      imuBadReads = imuSameReads = 0;
      return true;
    }
  }
  return false;
}

void initIMU() {
  checkpoint(CP_SENSOR_INIT);
  s.imuOK = imuConfigure();
  logf(s.imuOK ? "# IMU OK (0x%02X)" : "# IMU NOT FOUND", imuAddr);
}

void sendAlert(T::AlertCode code, T::AlertSeverity sev, const char* msg);

void updateIMU(uint32_t now) {
  if (!s.fiveV) return;
  if (!s.imuOK) {
    // Lost (or never found): keep trying to bring it back, in flight too.
    if (now - imuRetryMs >= IMU_RETRY_MS) {
      imuRetryMs = now;
      if (imuConfigure()) {
        s.imuOK = true;
        logf("# IMU recovered");
      }
    }
    return;
  }

  uint8_t raw[12];
  bool ok = imuRead(IMU_OUTX_L_G, raw, 12);
  if (ok) {
    // A live sensor always has noise in the low bits: identical output for
    // 250 ms means it reset to power-down and stopped sampling.
    imuSameReads = memcmp(raw, imuLastRaw, 12) == 0 ? imuSameReads + 1 : 0;
    memcpy(imuLastRaw, raw, 12);
    bool accelZero = !(raw[6] | raw[7] | raw[8] | raw[9] | raw[10] | raw[11]);  // impossible with gravity
    if (accelZero || imuSameReads >= IMU_STUCK_READS) ok = false;
  }
  if (!ok) {
    if (++imuBadReads >= IMU_FAIL_READS || imuSameReads >= IMU_STUCK_READS) {
      s.imuOK = false;
      imuRetryMs = now;
      if (!imuAlertMs || now - imuAlertMs >= 10000) {  // a flaky connector can't flood the radio
        imuAlertMs = now;
        sendAlert(T::ALERT_SENSOR_FAULT, T::ALERT_CRITICAL, "IMU lost - using baro");
      }
    }
    return;  // never feed a bad sample to the flight detector
  }
  imuBadReads = 0;

  auto i16 = [&](uint8_t o) { return static_cast<int16_t>(raw[o] | (raw[o + 1] << 8)); };
  s.gx = i16(0) * IMU_GYRO_RADS; s.gy = i16(2) * IMU_GYRO_RADS; s.gz = i16(4) * IMU_GYRO_RADS;
  s.ax = i16(6) * IMU_ACC_MS2;   s.ay = i16(8) * IMU_ACC_MS2;   s.az = i16(10) * IMU_ACC_MS2;

  uint32_t us = micros();
  float dt = lastImuUs ? (us - lastImuUs) / 1e6f : 0.0f;
  lastImuUs = us;
  if (dt > 0.0f && dt < 0.5f) madgwickUpdate(s.gx, s.gy, s.gz, s.ax, s.ay, s.az, dt);

  float gyroDps = sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz) * 57.29578f;
  flight.imuSample(now, s.ax, s.ay, s.az, gyroDps);

  // One-off sanity check on the ground: at rest the accelerometer must read 1 g.
  // Catches a different IMU variant (wrong scale) before it matters.
  if (imuRestN != 255 && flight.phase() == T::PHASE_IDLE && gyroDps < 3.0f) {
    imuRestSum += sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az) / 9.80665f;
    if (++imuRestN >= 100) {
      float g = imuRestSum / imuRestN;
      imuRestN = 255;
      int mg = static_cast<int>(g * 1000.0f + 0.5f);  // printf has no %f here
      logf("# IMU rest check: %d mg (expect ~1000)", mg);
      if (g < 0.85f || g > 1.15f) {
        char msg[T::ALERT_MESSAGE_LEN];
        snprintf(msg, sizeof msg, "IMU reads %d mg at rest", mg);
        sendAlert(T::ALERT_SENSOR_FAULT, T::ALERT_CRITICAL, msg);
      }
    }
  }
}

// ============================================================== barometer (MS5607, non-blocking)
uint8_t baroAddr = 0x76;
uint16_t prom[8];

bool baroCmd(uint8_t c) {
  Wire.beginTransmission(baroAddr);
  Wire.write(c);
  return Wire.endTransmission() == 0;
}

bool baroRead(uint8_t n, uint32_t& out) {
  if (Wire.requestFrom(baroAddr, n) != n) return false;
  out = 0;
  for (uint8_t i = 0; i < n; i++) out = (out << 8) | static_cast<uint8_t>(Wire.read());
  return true;
}

bool promCrcOk() {
  uint16_t p[8];
  memcpy(p, prom, sizeof p);
  uint16_t original = p[7] & 0x000F;
  p[7] &= 0xFF00;
  uint16_t rem = 0;
  for (int i = 0; i < 16; i++) {
    rem ^= (i % 2 == 0) ? (p[i / 2] >> 8) : (p[i / 2] & 0x00FF);
    for (int bit = 8; bit > 0; bit--) rem = (rem & 0x8000) ? (rem << 1) ^ 0x3000 : (rem << 1);
  }
  return ((rem >> 12) & 0x000F) == original;
}

bool baroTryBegin(uint8_t addr) {
  baroAddr = addr;
  if (!baroCmd(0x1E)) return false;  // reset
  delay(5);
  for (uint8_t i = 0; i < 8; i++) {
    uint32_t v;
    if (!baroCmd(0xA0 + 2 * i) || !baroRead(2, v)) return false;
    prom[i] = static_cast<uint16_t>(v);
  }
  return prom[0] != 0 && prom[0] != 0xFFFF && promCrcOk();
}

enum class BaroStep : uint8_t { IDLE, WAIT_D1, WAIT_D2 };
BaroStep baroStep = BaroStep::IDLE;
uint32_t baroStepMs = 0, baroD1 = 0;
uint8_t baroFails = 0, baroSpikes = 0;
uint32_t baroRetryMs = 0, baroAlertMs = 0;
constexpr uint32_t BARO_PERIOD_MS = 40;     // 25 Hz
constexpr uint32_t BARO_CONVERT_MS = 10;    // OSR 4096 needs 9.04 ms
constexpr uint32_t BARO_RETRY_MS = 500;
constexpr int32_t  BARO_MAX_JUMP_PA = 1000; // ~85 m in 40 ms: never real, so it's a glitch

void initBaro() {
  checkpoint(CP_SENSOR_INIT);
  s.baroOK = baroTryBegin(0x76) || baroTryBegin(0x77);
  baroStep = BaroStep::IDLE;
  baroFails = 0;
  logf("# Barometer %s", s.baroOK ? "OK" : "NOT FOUND");
}

int32_t baroCompensate(uint32_t d1, uint32_t d2) {
  int64_t dT = static_cast<int64_t>(d2) - (static_cast<int64_t>(prom[5]) << 8);
  int64_t temp = 2000 + ((dT * prom[6]) >> 23);
  int64_t off = (static_cast<int64_t>(prom[2]) << 17) + ((static_cast<int64_t>(prom[4]) * dT) >> 6);
  int64_t sens = (static_cast<int64_t>(prom[1]) << 16) + ((static_cast<int64_t>(prom[3]) * dT) >> 7);
  if (temp < 2000) {
    int64_t t2 = (dT * dT) >> 31;
    int64_t off2 = (61 * (temp - 2000) * (temp - 2000)) >> 4;
    int64_t sens2 = 2 * (temp - 2000) * (temp - 2000);
    if (temp < -1500) {
      off2 += 15 * (temp + 1500) * (temp + 1500);
      sens2 += 8 * (temp + 1500) * (temp + 1500);
    }
    off -= off2;
    sens -= sens2;
  }
  return static_cast<int32_t>((((static_cast<int64_t>(d1) * sens) >> 21) - off) >> 15);
}

void sendAlert(T::AlertCode code, T::AlertSeverity sev, const char* msg);

void baroFailed() {
  baroStep = BaroStep::IDLE;
  if (++baroFails < 10) return;
  uint32_t now = millis();
  s.baroOK = false;
  baroRetryMs = now;
  if (!baroAlertMs || now - baroAlertMs >= 10000) {
    baroAlertMs = now;
    sendAlert(T::ALERT_SENSOR_FAULT, T::ALERT_CRITICAL, flight.inFlight() ? "baro lost - using IMU" : "baro lost");
  }
}

void onPressure(uint32_t now, uint32_t pa) {
  s.pressurePa = pa;
  if (s.groundPa <= 0.0f) {
    s.groundPa = static_cast<float>(pa);
    flight.resetBaro();
  } else if (flight.phase() == T::PHASE_ARMED) {
    s.groundPa += (static_cast<float>(pa) - s.groundPa) * 0.005f;  // absorb slow drift on the pad
  }
  float alt = 44330.0f * (1.0f - powf(static_cast<float>(pa) / s.groundPa, 0.190295f));
  if (alt == alt) flight.baroSample(now, alt);
}

void updateBaro(uint32_t now) {
  if (!s.fiveV) return;
  if (!s.baroOK) {
    // Lost (or never found): keep trying, in flight too. ~8 ms per attempt.
    if (now - baroRetryMs >= BARO_RETRY_MS) {
      baroRetryMs = now;
      s.baroOK = baroTryBegin(0x76) || baroTryBegin(0x77);
      if (s.baroOK) {
        baroStep = BaroStep::IDLE;
        baroFails = 0;
        baroStepMs = now;
        logf("# Barometer recovered");
      }
    }
    return;
  }
  uint32_t v;
  switch (baroStep) {
    case BaroStep::IDLE:
      if (now - baroStepMs < BARO_PERIOD_MS) return;
      if (!baroCmd(0x48)) return baroFailed();  // convert D1 (pressure)
      baroStepMs = now;
      baroStep = BaroStep::WAIT_D1;
      break;
    case BaroStep::WAIT_D1:
      if (now - baroStepMs < BARO_CONVERT_MS) return;
      if (!baroCmd(0x00) || !baroRead(3, v)) return baroFailed();
      baroD1 = v;
      if (!baroCmd(0x58)) return baroFailed();  // convert D2 (temperature)
      baroStepMs = now;
      baroStep = BaroStep::WAIT_D2;
      break;
    case BaroStep::WAIT_D2: {
      if (now - baroStepMs < BARO_CONVERT_MS) return;
      if (!baroCmd(0x00) || !baroRead(3, v)) return baroFailed();
      baroStep = BaroStep::IDLE;
      int32_t pa = baroCompensate(baroD1, v);
      if (pa < 1000 || pa > 120000) return baroFailed();
      baroFails = 0;
      // One wild reading must not fake an apogee: skip big jumps, but accept
      // the 4th in a row so a real change (e.g. after a dropout) re-syncs.
      if (s.pressurePa && labs(pa - static_cast<int32_t>(s.pressurePa)) > BARO_MAX_JUMP_PA && ++baroSpikes <= 3) break;
      baroSpikes = 0;
      onPressure(now, static_cast<uint32_t>(pa));
      break;
    }
  }
}

// ============================================================== power
uint32_t lastPowerMs = 0;

void initFuelGauge() {
  checkpoint(CP_SENSOR_INIT);
  s.fuelGaugeOK = fuelGauge.begin(&Wire);
  logf("# Fuel gauge %s", s.fuelGaugeOK ? "OK" : "NOT FOUND");
}

void updatePower(uint32_t now) {
  if (now - lastPowerMs < (s.fuelGaugeOK ? 2000u : 5000u)) return;
  lastPowerMs = now;
  if (!s.fuelGaugeOK) {
    // The gauge runs off the battery: on USB alone it isn't there. Pick it up
    // when a battery is connected later (quiet: no log spam while absent).
    if (flight.inFlight() || !fuelGauge.begin(&Wire)) return;
    s.fuelGaugeOK = true;
    logf("# Fuel gauge OK");
  }
  float v = fuelGauge.cellVoltage();
  if (v > 0.0f && v < 6.0f) s.batteryMV = static_cast<uint16_t>(v * 1000.0f);
}

void initSensorBoard() {
  initIMU();
  rp2040.wdt_reset();
  initBaro();
  rp2040.wdt_reset();
}

uint32_t dvrReadyAtMs = 0;
uint32_t fiveVOffAtMs = 0;

void setFiveV(bool on, uint32_t now) {
  if (on && s.fiveV) {          // already on: just re-probe anything missing
    if (!s.imuOK) initIMU();
    if (!s.baroOK) initBaro();
    return;
  }
  s.fiveV = on;
  crumb(on ? CR_5V_ON : CR_5V_OFF);
  digitalWrite(PIN_5V_EN, on ? HIGH : LOW);
  fiveVOffAtMs = 0;
  if (on) {
    delay(20);
    initSensorBoard();
    dvrReadyAtMs = now + DVR_BOOT_MS;
  } else {
    s.imuOK = false;
    s.baroOK = false;
    dvrRecording = false;       // camera lost power
    dvrWanted = false;
    logOnDvrConfirm = false;
    dvrConfirmed = false;
  }
}

// ============================================================== EEPROM flight log (24LC512)
// [0..15] two header slots holding the write offset (alternating, CRC'd)
// [16 .. LOG_END) packets, back to back
// [LOG_END .. 64K) flight-state record, so a brownout mid-flight can resume
constexpr uint8_t  EE_ADDR       = 0x50;
constexpr uint32_t EE_SIZE       = 65536;
constexpr uint8_t  EE_PAGE       = 128;
constexpr uint32_t LOG_START     = 16;
constexpr uint32_t LOG_END       = EE_SIZE - 16;
constexpr uint32_t STATE_ADDR    = LOG_END;
constexpr uint16_t HEADER_MAGIC  = 0xF109;
constexpr uint16_t STATE_MAGIC   = 0xF1A7;

uint32_t logOffset = LOG_START;
bool headerNextB = false, headerDirty = false;
uint32_t headerWrittenMs = 0;

bool eeWrite(uint32_t addr, const uint8_t* data, uint8_t len) {
  checkpoint(CP_LOG_WRITE);
  Wire.beginTransmission(EE_ADDR);
  Wire.write(static_cast<uint8_t>(addr >> 8));
  Wire.write(static_cast<uint8_t>(addr));
  Wire.write(data, len);
  if (Wire.endTransmission() != 0) return false;
  delay(5);  // page write cycle (sleeps)
  return true;
}

bool eeRead(uint32_t addr, uint8_t* data, uint8_t len) {
  Wire.beginTransmission(EE_ADDR);
  Wire.write(static_cast<uint8_t>(addr >> 8));
  Wire.write(static_cast<uint8_t>(addr));
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(EE_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) data[i] = Wire.read();
  return true;
}

bool readHeaderSlot(uint32_t slot, uint32_t& off) {
  uint8_t r[8];
  if (!eeRead(slot, r, 8)) return false;
  if (((r[0] << 8) | r[1]) != HEADER_MAGIC) return false;
  if (T::crc16(r, 6) != ((r[6] << 8) | r[7])) return false;
  uint32_t o = (static_cast<uint32_t>(r[2]) << 24) | (static_cast<uint32_t>(r[3]) << 16) |
               (static_cast<uint32_t>(r[4]) << 8) | r[5];
  if (o < LOG_START || o > LOG_END) return false;
  off = o;
  return true;
}

bool writeHeaderSlot(uint32_t slot, uint32_t off) {
  uint8_t r[8] = {HEADER_MAGIC >> 8, HEADER_MAGIC & 0xFF,
                  static_cast<uint8_t>(off >> 24), static_cast<uint8_t>(off >> 16),
                  static_cast<uint8_t>(off >> 8), static_cast<uint8_t>(off), 0, 0};
  uint16_t c = T::crc16(r, 6);
  r[6] = c >> 8;
  r[7] = c & 0xFF;
  return eeWrite(slot, r, 8);
}

void flushHeader(uint32_t now) {
  if (!s.flashOK || !headerDirty) return;
  if (writeHeaderSlot(headerNextB ? 8 : 0, logOffset)) {
    headerNextB = !headerNextB;
    headerDirty = false;
  }
  headerWrittenMs = now;
}

// The header is only written once a second, so after a reset walk forward
// over any valid packets written since. Stops at the 0xFF terminator written
// after each packet, a bad CRC, or a timestamp jump (old data from a previous log).
uint32_t recoverLogEnd(uint32_t off) {
  uint8_t pkt[T::MAX_PACKET_SIZE];
  uint32_t lastTs = 0;
  bool first = true;
  for (int n = 0; n < 400 && off + 6 <= LOG_END; n++) {
    if (!eeRead(off, pkt, 4)) break;
    size_t len = T::packetSize(pkt[3]);
    if (pkt[0] != T::MAGIC_0 || pkt[1] != T::MAGIC_1 || pkt[2] != T::PROTOCOL_VERSION) break;
    if (len < 12 || off + len > LOG_END) break;
    if (!eeRead(off + 4, pkt + 4, static_cast<uint8_t>(len - 4)) || !T::validPacket(pkt, len)) break;
    uint32_t ts = T::readU32(pkt, 6);
    if (!first && (ts < lastTs || ts - lastTs > 6000)) break;
    first = false;
    lastTs = ts;
    off += len;
  }
  return off;
}

bool logBegin() {
  uint32_t a = 0, b = 0;
  bool va = readHeaderSlot(0, a), vb = readHeaderSlot(8, b);
  if (va || vb) {
    bool useA = va && (!vb || a >= b);
    logOffset = useA ? a : b;
    headerNextB = useA;
    uint32_t recovered = recoverLogEnd(logOffset);
    if (recovered != logOffset) {
      logf("# Log: recovered %lu bytes written after the last header save", (unsigned long)(recovered - logOffset));
      logOffset = recovered;
      headerDirty = true;
    }
    return true;
  }
  // Blank chip (or no chip): try to initialise
  logOffset = LOG_START;
  headerNextB = false;
  const uint8_t term[2] = {0xFF, 0xFF};
  return writeHeaderSlot(0, LOG_START) && eeWrite(LOG_START, term, 2);
}

void clearLog() {
  logOffset = LOG_START;
  writeHeaderSlot(0, LOG_START);
  writeHeaderSlot(8, LOG_START);
  const uint8_t term[2] = {0xFF, 0xFF};
  eeWrite(LOG_START, term, 2);
  headerNextB = true;
  headerDirty = false;
  s.flashBytes = 0;
  s.logFull = false;
}

void stopLogging(uint32_t now);

void logPacket(const uint8_t* buf, size_t len, uint32_t now) {
  if (!s.flashOK || !s.recording) return;
  if (logOffset + len > LOG_END) {
    s.logFull = true;
    stopLogging(now);
    return;
  }
  size_t done = 0;
  while (done < len) {
    uint32_t room = EE_PAGE - (logOffset % EE_PAGE);
    size_t chunk = len - done < room ? len - done : room;
    uint8_t tmp[EE_PAGE];
    memcpy(tmp, buf + done, chunk);
    size_t wlen = chunk;
    // Append a 0xFF 0xFF terminator in the same page write (free) so a
    // post-reset scan knows exactly where this log ends.
    if (done + chunk == len && room - chunk >= 2 && logOffset + chunk + 2 <= LOG_END) {
      tmp[wlen++] = 0xFF;
      tmp[wlen++] = 0xFF;
    }
    if (!eeWrite(logOffset, tmp, static_cast<uint8_t>(wlen))) {
      s.flashErrors++;
      return;
    }
    logOffset += chunk;
    done += chunk;
    s.flashBytes += chunk;
  }
  headerDirty = true;
}

uint16_t flashPercent() {
  uint32_t pct = (logOffset - LOG_START) * 100UL / (LOG_END - LOG_START);
  return static_cast<uint16_t>(pct > 100 ? 100 : pct);
}

// Phase + ground pressure, written on each phase change (a handful of writes
// per flight). Lets the FC resume after a brownout, which wipes the scratch registers.
void saveFlightState() {
  if (!s.flashOK) return;
  uint8_t r[10];
  r[0] = STATE_MAGIC >> 8;
  r[1] = STATE_MAGIC & 0xFF;
  r[2] = flight.phase();
  r[3] = (s.recording ? PF_RECORDING : 0) | (s.fiveV ? PF_5V : 0) | (dvrWanted ? PF_DVR : 0);
  memcpy(r + 4, &s.groundPa, 4);
  uint16_t c = T::crc16(r, 8);
  r[8] = c >> 8;
  r[9] = c & 0xFF;
  eeWrite(STATE_ADDR, r, sizeof r);
}

bool loadFlightState(uint8_t& phase, uint8_t& flags, float& groundPa) {
  uint8_t r[10];
  if (!eeRead(STATE_ADDR, r, sizeof r)) return false;
  if (((r[0] << 8) | r[1]) != STATE_MAGIC || T::crc16(r, 8) != ((r[8] << 8) | r[9])) return false;
  phase = r[2];
  flags = r[3];
  memcpy(&groundPa, r + 4, 4);
  return true;
}

constexpr uint32_t CRUMB_ADDR = STATE_ADDR + 10;  // 6 bytes, up to the end of the chip

void crumb(uint8_t ev) {
  if (!s.flashOK) return;
  uint32_t ds = millis() / 100;
  uint8_t r[6] = {0xB5, ev, static_cast<uint8_t>(ds >> 16), static_cast<uint8_t>(ds >> 8), static_cast<uint8_t>(ds), 0};
  r[5] = r[0] ^ r[1] ^ r[2] ^ r[3] ^ r[4];
  eeWrite(CRUMB_ADDR, r, sizeof r);
}

void reportLastCrumb() {
  static const char* names[] = {"?", "boot", "5V on", "5V off", "arm", "disarm", "camera button", "record start", "record stop"};
  static const char* phases[] = {"IDLE", "ARMED", "BOOST", "COAST", "DESCENT", "CHUTE", "LANDED"};
  uint8_t r[6];
  if (!s.flashOK || !eeRead(CRUMB_ADDR, r, sizeof r) || r[0] != 0xB5 || (r[0] ^ r[1] ^ r[2] ^ r[3] ^ r[4]) != r[5]) {
    logf("# Last action before reset: unknown");
    return;
  }
  uint32_t ds = (static_cast<uint32_t>(r[2]) << 16) | (r[3] << 8) | r[4];
  char what[24];
  if (r[1] >= CR_PHASE && r[1] < CR_PHASE + 7) snprintf(what, sizeof what, "phase %s", phases[r[1] - CR_PHASE]);
  else snprintf(what, sizeof what, "%s", r[1] <= CR_REC_STOP ? names[r[1]] : "?");
  logf("# Last action before reset: %s at %lu.%lu s uptime", what, (unsigned long)(ds / 10), (unsigned long)(ds % 10));
}

// DUMP: print every logged packet as a hex line. Understands v1 logs too
// (FAST was 40 bytes then) so old flights can still be pulled off after updating.
void dumpLog(uint32_t from = LOG_START) {
  if (!s.flashOK) { logf("# No EEPROM detected"); return; }
  if (from < LOG_START || from > logOffset) { logf("# Bad DUMP offset (valid %lu..%lu)", (unsigned long)LOG_START, (unsigned long)logOffset); return; }
  if (flight.inFlight()) { logf("# DUMP refused in flight"); return; }
  checkpoint(CP_DUMP);
  logf("# FLASH DUMP START");
  uint8_t pkt[T::MAX_PACKET_SIZE];
  uint32_t pos = from, count = 0;
  while (pos + 4 <= logOffset) {
    rp2040.wdt_reset();
    if (!eeRead(pos, pkt, 4)) { logf("# READ ERROR"); break; }
    if (pkt[0] != T::MAGIC_0 || pkt[1] != T::MAGIC_1) { logf("# Lost sync at offset %lu", (unsigned long)pos); break; }
    size_t len = (pkt[2] == 1 && pkt[3] == T::PACKET_FAST) ? 40 : T::packetSize(pkt[3]);
    if (len < 4 || pos + len > logOffset) break;
    if (!eeRead(pos + 4, pkt + 4, static_cast<uint8_t>(len - 4))) { logf("# READ ERROR"); break; }
    if (!printHex(pkt, len, true)) break;
    pos += len;
    count++;
  }
  logf("# FLASH DUMP END - %lu packets", (unsigned long)count);
}

// ============================================================== radio
uint16_t seqFast = 0, seqStatus = 0, seqOrient = 0, seqAck = 0, seqAlert = 0, seqEvent = 0;
uint16_t seqFastLog = 0, seqStatusLog = 0, seqOrientLog = 0;  // logged packets count separately
uint32_t rxEnteredMs = 0, txEnteredMs = 0;
bool wasRx = false, wasTx = false;

void setupRadio() {
  SPI.setSCK(PIN_LORA_SCK);
  SPI.setTX(PIN_LORA_MOSI);
  SPI.setRX(PIN_LORA_MISO);
  pinMode(PIN_LORA_RST, OUTPUT);
  digitalWrite(PIN_LORA_RST, LOW);
  delay(10);
  digitalWrite(PIN_LORA_RST, HIGH);
  delay(10);
  s.loraOK = rf95.init();
  if (s.loraOK) {
    rf95.setFrequency(LORA_FREQ_MHZ);
    rf95.setTxPower(LORA_TX_DBM, false);
    rf95.setSpreadingFactor(LORA_SF);
    rf95.setSignalBandwidth(LORA_BW_HZ);
    rf95.setCodingRate4(LORA_CR_DENOM);
  }
  logf("# LoRa %s", s.loraOK ? "OK" : "NOT FOUND");
}

// True when a packet may be sent now: not mid-transmission, and the radio has
// listened for at least 60 ms so ground commands get a window.
bool radioReady(uint32_t now) {
  if (!s.loraOK) return true;
  uint8_t mode = rf95.mode();
  bool inRx = mode == RHGenericDriver::RHModeRx;
  if (inRx && !wasRx) rxEnteredMs = now;
  wasRx = inRx;
  if (mode == RHGenericDriver::RHModeTx) return false;
  if (!inRx) return true;
  // Listen after every packet: the ground station sends commands right after
  // hearing us. Longer on the ground, where commands matter and rates are low.
  uint32_t listen = flight.inFlight() ? 60 : 120;
  uint32_t inRxMs = now - rxEnteredMs;
  if (inRxMs < listen) return false;
  // Never start transmitting over a packet that is arriving (max 150 ms extra).
  uint8_t stat = rf95.spiRead(RH_RF95_REG_18_MODEM_STAT);
  if ((stat & (RH_RF95_MODEM_STATUS_SIGNAL_SYNCHRONIZED | RH_RF95_MODEM_STATUS_HEADER_INFO_VALID)) && inRxMs < listen + 150)
    return false;
  return true;
}

void checkRadioStuck(uint32_t now) {
  if (!s.loraOK) return;
  bool inTx = rf95.mode() == RHGenericDriver::RHModeTx;
  if (inTx && !wasTx) txEnteredMs = now;
  wasTx = inTx;
  if (inTx && now - txEnteredMs >= 1000) {
    rf95.setModeIdle();
    wasTx = false;
    logf("# Radio stuck in TX - forced idle");
  }
}

// Send one packet: hex to USB if streaming, then radio. Never blocks: RH's
// send() would wait for a previous TX, so we refuse while still transmitting.
bool transmit(const uint8_t* buf, size_t len) {
  bool sent = true;
  if (s.loraOK) {
    if (rf95.mode() == RHGenericDriver::RHModeTx) return false;
    checkpoint(CP_RADIO_TX);
    sent = rf95.send(buf, len);
  }
  if (sent && rawStream) printHex(buf, len);
  return sent;
}

void sendAlert(T::AlertCode code, T::AlertSeverity sev, const char* msg) {
  T::AlertData d;
  d.code = code;
  d.severity = sev;
  memset(d.message, 0, sizeof d.message);
  strncpy(d.message, msg, sizeof d.message - 1);
  uint8_t buf[T::ALERT_PACKET_SIZE];
  size_t n = T::serializeAlert(d, seqAlert++, millis(), buf);
  transmit(buf, n);
  logf("# ALERT: %s", msg);
}

// Phase-change events: each is sent twice for reliability.
struct QueuedEvent { uint8_t buf[T::EVENT_PACKET_SIZE]; uint8_t sendsLeft; };
QueuedEvent eventQueue[4];
uint8_t eventHead = 0, eventCount = 0;

void queueEventTx(const uint8_t* buf) {
  if (eventCount == 4) { eventHead = (eventHead + 1) % 4; eventCount--; }
  QueuedEvent& e = eventQueue[(eventHead + eventCount) % 4];
  memcpy(e.buf, buf, T::EVENT_PACKET_SIZE);
  e.sendsLeft = 2;
  eventCount++;
}

// ============================================================== packet builders
uint8_t buildStatusFlags() {
  return (s.recording ? T::STATUS_RECORDING : 0) | (s.fiveV ? T::STATUS_5V_ACTIVE : 0) |
         (s.gpsFix ? T::STATUS_GPS_FIX : 0) | (s.gpsOK ? T::STATUS_GPS_OK : 0) |
         (s.baroOK ? T::STATUS_BARO_OK : 0) | (s.imuOK ? T::STATUS_IMU_OK : 0) |
         (s.flashOK ? T::STATUS_FLASH_OK : 0) | (s.loraOK ? T::STATUS_LORA_OK : 0);
}

int16_t clamp16(float v) {
  if (!(v == v)) return 0;
  return static_cast<int16_t>(v > 32767.0f ? 32767.0f : (v < -32767.0f ? -32767.0f : v));
}

size_t buildFast(uint8_t* buf, uint16_t seq, uint32_t now) {
  T::FastData d;
  d.latitude_e6 = static_cast<int32_t>(s.lat * 1e6);
  d.longitude_e6 = static_cast<int32_t>(s.lon * 1e6);
  d.altitude_dm = clamp16(flight.altitude() * 10.0f);
  d.accel_x_mg = clamp16(s.ax / Flight::G * 1000.0f);
  d.accel_y_mg = clamp16(s.ay / Flight::G * 1000.0f);
  d.accel_z_mg = clamp16(s.az / Flight::G * 1000.0f);
  d.gyro_x_cdeg = clamp16(s.gx * 5729.578f);
  d.gyro_y_cdeg = clamp16(s.gy * 5729.578f);
  d.gyro_z_cdeg = clamp16(s.gz * 5729.578f);
  d.pressure_pa = s.pressurePa;
  d.status = buildStatusFlags();
  d.gps_satellites = s.sats;
  d.phase = flight.phase();
  d.flags2 = (s.fuelGaugeOK ? T::FLAG2_FUEL_GAUGE_OK : 0) |
             (flight.phase() == T::PHASE_ARMED ? T::FLAG2_ARMED : 0) |
             (s.muted ? T::FLAG2_BUZZER_MUTED : 0) | (s.warmRestart ? T::FLAG2_WARM_RESTART : 0) |
             (s.logFull ? T::FLAG2_LOG_FULL : 0) | (dvrRecording ? T::FLAG2_CAMERA_REC : 0) |
             (dvrConfirmed ? T::FLAG2_DVR_CONFIRMED : 0);
  d.vspeed_dms = clamp16(flight.vspeed() * 10.0f);
  return T::serializeFast(d, seq, now, buf);
}

size_t buildStatus(uint8_t* buf, uint16_t seq, uint32_t now) {
  T::StatusData d;
  d.battery_mv = s.batteryMV;
  d.flash_percent = s.flashOK ? flashPercent() : 0;
  d.lora_rssi = -127;  // ground station fills these in
  d.lora_snr = 0;
  d.gps_satellites = s.sats;
  d.status = buildStatusFlags();
  d.flash_bytes_written = s.flashBytes;
  d.flash_errors = s.flashErrors;
  d.gps_unix_time = s.gpsUnixTime;
  return T::serializeStatus(d, seq, now, buf);
}

size_t buildOrientation(uint8_t* buf, uint16_t seq, uint32_t now) {
  float w, x, y, z;
  calibratedQuat(w, x, y, z);
  T::OrientationData d;
  d.quat_w = clamp16(w * 10000.0f);
  d.quat_x = clamp16(x * 10000.0f);
  d.quat_y = clamp16(y * 10000.0f);
  d.quat_z = clamp16(z * 10000.0f);
  d.calibration = madgwickUpdates >= 200 ? (3 << 6) : 0;
  d.reserved = 0;
  return T::serializeOrientation(d, seq, now, buf);
}

// ============================================================== buzzer
struct Beep { uint16_t on, off; };
const Beep BEEP_BOOT[]    = {{800, 0}};
const Beep BEEP_GPS[]     = {{120, 120}, {120, 0}};
const Beep BEEP_ARMED[]   = {{80, 80}, {80, 80}, {300, 0}};
const Beep BEEP_DISARM[]  = {{300, 0}};
const Beep BEEP_REC_ON[]  = {{100, 100}, {100, 100}, {100, 0}};
const Beep BEEP_REC_OFF[] = {{100, 100}, {100, 100}, {100, 100}, {100, 100}, {100, 0}};
const Beep BG_IDLE[]      = {{40, 4960}};
const Beep BG_ARMED[]     = {{60, 140}, {60, 1740}};
const Beep BG_FAULT[]     = {{80, 150}};
const Beep BG_BEACON[]    = {{600, 1400}};

const Beep* bzPattern = nullptr;
uint8_t bzCount = 0, bzIndex = 0;
bool bzRepeat = false, bzEvent = false, bzOn = false;
uint32_t bzPhaseMs = 0;

void bzOutput(bool on) {
  bzOn = on;
  analogWrite(PIN_BUZZER, on && !s.muted ? BUZZER_VOLUME : 0);
}

void bzStart(const Beep* p, uint8_t n, bool repeat, bool event) {
  if (!event && p == bzPattern) return;
  bzPattern = p;
  bzCount = n;
  bzIndex = 0;
  bzRepeat = repeat;
  bzEvent = event;
  bzPhaseMs = millis();
  if (p) bzOutput(true); else bzOutput(false);
}

template <size_t N> void beep(const Beep (&p)[N]) { bzStart(p, N, false, true); }
template <size_t N> void background(const Beep (&p)[N]) { if (!bzEvent) bzStart(p, N, true, false); }
void backgroundSilent() { if (!bzEvent && bzPattern) bzStart(nullptr, 0, false, false); }

void updateBuzzer(uint32_t now) {
  if (!bzPattern) return;
  const Beep& b = bzPattern[bzIndex];
  if (static_cast<int32_t>(now - bzPhaseMs) < 0) return;  // beep() started later in this loop
  if (bzOn) {
    if (now - bzPhaseMs >= b.on) { bzOutput(false); bzPhaseMs = now; }
    return;
  }
  if (now - bzPhaseMs < b.off) return;
  if (++bzIndex >= bzCount) {
    if (!bzRepeat) { bzPattern = nullptr; bzEvent = false; bzOutput(false); return; }
    bzIndex = 0;
  }
  bzOutput(true);
  bzPhaseMs = now;
}

// ============================================================== recording (camera + log)
bool dvrPulse = false;
uint32_t dvrPulseEndMs = 0, dvrNextOkMs = 0;
uint32_t manualSessionMs = 0, landedAtMs = 0;

void dvrPress(uint32_t now) {
  if (dvrPulse || static_cast<int32_t>(now - dvrNextOkMs) < 0) return;
  digitalWrite(PIN_DVR, LOW);
  pinMode(PIN_DVR, OUTPUT);  // pull the camera's button pad to ground
  dvrPulse = true;
  crumb(CR_CAM_PRESS);
  dvrPulseEndMs = now + DVR_PRESS_MS;
  dvrNextOkMs = now + DVR_MIN_GAP_MS;
  dvrRecording = !dvrRecording;
  dvrConfirmed = false;
  logf("# camera button pressed -> should now be %s", dvrRecording ? "RECORDING" : "stopped");
}

// Presses the camera button whenever what we want differs from what it's doing.
void serviceDvr(uint32_t now) {
  if (dvrPulse) {
    if (static_cast<int32_t>(now - dvrPulseEndMs) >= 0) {
      pinMode(PIN_DVR, INPUT);  // release (float)
      dvrPulse = false;
    }
    return;
  }
  if (s.fiveV && dvrWanted != dvrRecording && static_cast<int32_t>(now - dvrReadyAtMs) >= 0) {
    dvrPress(now);
  }
}

void startLogging(uint32_t now) {
  logOnDvrConfirm = false;
  if (s.recording || !s.flashOK || s.logFull) return;
  s.recording = true;
  crumb(CR_REC_START);
  beep(BEEP_REC_ON);
}

void stopLogging(uint32_t now) {
  logOnDvrConfirm = false;
  if (!s.recording) return;
  s.recording = false;
  crumb(CR_REC_STOP);
  flushHeader(now);
  beep(BEEP_REC_OFF);
}

void stopEverything(uint32_t now) {
  manualSessionMs = 0;
  stopLogging(now);
  dvrWanted = false;
  if (s.fiveV) fiveVOffAtMs = now + FIVE_V_OFF_AFTER_STOP_MS;
}

void updateRecording(uint32_t now) {

  uint8_t ph = flight.phase();
  if (ph == T::PHASE_LANDED && (s.recording || dvrWanted) && now - landedAtMs >= STOP_AFTER_LANDING_MS) {
    stopEverything(now);
    sendAlert(T::ALERT_RECORDING_AUTO_STOPPED, T::ALERT_INFO, "landed - recording stopped");
  }
  // Manual RECORD on the ground: camera + log + 5V all time out, even if the
  // log never started (no chip / full) and only the camera is running.
  if (manualSessionMs && !flight.armedOrFlying() && ph != T::PHASE_LANDED && now - manualSessionMs >= MAX_MANUAL_RECORD_MS) {
    stopEverything(now);
    sendAlert(T::ALERT_RECORDING_AUTO_STOPPED, T::ALERT_WARNING, "max manual recording time");
  }
  static bool fullAlerted = false;
  if (s.logFull && !fullAlerted) sendAlert(T::ALERT_FLASH_FULL, T::ALERT_WARNING, "log full - recording stopped");
  fullAlerted = s.logFull;
  if (fiveVOffAtMs && static_cast<int32_t>(now - fiveVOffAtMs) >= 0 && !s.recording &&
      !flight.armedOrFlying()) {
    setFiveV(false, now);
  }
  if (s.flashOK && headerDirty && now - headerWrittenMs >= 1000) flushHeader(now);
}

// ============================================================== flight events
void onFlightEvent(const T::EventData& e, uint32_t now) {
  crumb(CR_PHASE + (e.phase < 7 ? e.phase : 0));
  static const char* names[] = {"IDLE", "ARMED", "BOOST", "COAST", "DESCENT", "CHUTE", "LANDED"};
  switch (e.phase) {
    case T::PHASE_ARMED:
      if (e.reason == T::REASON_ABORT) {
        stopLogging(now);
        sendAlert(T::ALERT_RECORDING_AUTO_STOPPED, T::ALERT_WARNING, "false launch - re-armed");
      } else {
        beep(BEEP_ARMED);
      }
      break;
    case T::PHASE_BOOST:
      manualSessionMs = 0;  // a real flight: landing decides when to stop
      startLogging(now);
      dvrWanted = true;
      fiveVOffAtMs = 0;
      break;
    case T::PHASE_LANDED:
      landedAtMs = now;
      break;
    case T::PHASE_IDLE:
      beep(BEEP_DISARM);
      break;
    default:
      break;
  }

  uint8_t buf[T::EVENT_PACKET_SIZE];
  T::serializeEvent(e, seqEvent++, now, buf);
  logPacket(buf, sizeof buf, now);
  queueEventTx(buf);
  if (rawStream) printHex(buf, sizeof buf);
  flushHeader(now);
  saveFlightState();
  logf("# PHASE %s  alt %d dm  max %d dm  peak %u cg", e.phase < 7 ? names[e.phase] : "?",
       e.altitude_dm, e.max_altitude_dm, e.peak_accel_cg);
}

// ============================================================== commands
T::AckResult cmdArm(uint32_t now) {
  if (flight.inFlight()) return T::ACK_LOCKED;
  if (flight.phase() == T::PHASE_ARMED) return T::ACK_IGNORED;
  setFiveV(true, now);
  if (!s.imuOK && !s.baroOK) return T::ACK_REFUSED;  // nothing to detect a launch with
  s.groundPa = 0;  // zero altitude at the pad
  flight.resetBaro();
  flight.arm(now);
  crumb(CR_ARM);
  if (DVR_START_ON_ARM) dvrWanted = true;
  fiveVOffAtMs = 0;
  return T::ACK_APPLIED;
}

T::AckResult cmdDisarm(uint32_t now) {
  if (flight.inFlight()) return T::ACK_LOCKED;
  if (flight.phase() == T::PHASE_IDLE) return T::ACK_IGNORED;
  flight.disarm(now);
  crumb(CR_DISARM);
  stopLogging(now);
  dvrWanted = false;
  if (s.fiveV) fiveVOffAtMs = now + 6000;  // let the camera finish its file
  return T::ACK_APPLIED;
}

T::AckResult handleCommand(uint8_t cmd, uint32_t param, uint32_t now) {
  checkpoint(CP_COMMANDS);
  bool flying = flight.inFlight();
  switch (cmd) {
    case T::CMD_BUZZER_MUTE:   s.muted = true; bzOutput(bzOn); return T::ACK_APPLIED;
    case T::CMD_BUZZER_UNMUTE: s.muted = false; return T::ACK_APPLIED;
    case T::CMD_ARM:           return cmdArm(now);
    case T::CMD_DISARM:        return cmdDisarm(now);
    default: break;
  }
  if (flying) return T::ACK_LOCKED;  // nothing below is allowed in flight

  switch (cmd) {
    case T::CMD_START_RECORDING:
      if (s.recording) return T::ACK_IGNORED;
      if (!s.fiveV) setFiveV(true, now);
      dvrWanted = true;
      fiveVOffAtMs = 0;
      manualSessionMs = now;
      if (dvrConfirmed && dvrRecording) startLogging(now);  // DVR already confirmed (e.g. at ARM): no new press
      else logOnDvrConfirm = true;
      return s.flashOK ? T::ACK_APPLIED : T::ACK_REFUSED;
    case T::CMD_STOP_RECORDING:
      stopEverything(now);
      return T::ACK_APPLIED;
    case T::CMD_CLEAR_FLASH:
      if (s.recording) return T::ACK_REFUSED;
      clearLog();
      return T::ACK_APPLIED;
    case T::CMD_CALIBRATE_IMU:
      calibrateIMUUpright();
      return T::ACK_APPLIED;
    case T::CMD_CALIBRATE_BAROMETER:
      s.groundPa = 0;
      flight.resetBaro();
      return T::ACK_APPLIED;
    case T::CMD_5V_ON:
      setFiveV(true, now);
      return T::ACK_APPLIED;
    case T::CMD_5V_OFF:
      if (flight.phase() == T::PHASE_ARMED) return T::ACK_REFUSED;  // disarm first
      setFiveV(false, now);
      return T::ACK_APPLIED;
    case T::CMD_DVR_TRIGGER:
      dvrPress(now);
      dvrWanted = dvrRecording;  // debug press: accept the new state
      return T::ACK_APPLIED;
    case T::CMD_DVR_STATE:
      // The operator looked at the DVR light. Believe them; serviceDvr presses
      // again if that isn't what we want.
      if (!s.fiveV) return T::ACK_IGNORED;
      dvrRecording = param != 0;
      dvrConfirmed = dvrRecording && dvrWanted;
      logf("# DVR reported %s (want %s)", dvrRecording ? "recording" : "not recording", dvrWanted ? "recording" : "stopped");
      if (dvrRecording && dvrWanted && logOnDvrConfirm) startLogging(now);  // confirmed: log from here
      return T::ACK_APPLIED;
    default:
      return T::ACK_UNKNOWN;
  }
}

void sendAck(uint16_t seq, uint8_t cmd, T::AckResult r, bool viaRadio) {
  T::AckData d{seq, cmd, static_cast<uint8_t>(r)};
  uint8_t buf[T::ACK_PACKET_SIZE];
  size_t n = T::serializeAck(d, seqAck++, buf);
  printHex(buf, n);
  if (viaRadio && s.loraOK && rf95.mode() != RHGenericDriver::RHModeTx) rf95.send(buf, n);
}

void checkRadioCommands(uint32_t now) {
  if (!s.loraOK) return;
  checkpoint(CP_RADIO_RX);
  if (!rf95.available()) return;
  uint8_t buf[RH_RF95_MAX_MESSAGE_LEN];
  uint8_t len = sizeof buf;
  if (!rf95.recv(buf, &len)) return;
  T::CommandData c;
  if (T::parseCommand(buf, len, c)) {
    T::AckResult r = handleCommand(c.command, c.param, now);
    logf("# radio cmd 0x%02X -> %u", c.command, r);
    sendAck(c.sequence, c.command, r, true);
  }
}

void printStatus(uint32_t now) {
  static const char* names[] = {"IDLE", "ARMED", "BOOST", "COAST", "DESCENT", "CHUTE", "LANDED"};
  logf("# phase=%s 5V=%d imu=%d baro=%d gps=%d fix=%d sats=%u lora=%d flash=%d(%u%%) rec=%d gauge=%d batt=%umV alt=%ddm",
       names[flight.phase()], s.fiveV, s.imuOK, s.baroOK, s.gpsOK, s.gpsFix, s.sats, s.loraOK,
       s.flashOK, flashPercent(), s.recording, s.fuelGaugeOK, s.batteryMV, clamp16(flight.altitude() * 10.0f));
  logf("# gps bytes=%lu ubx=%lu navpvt=%lu ckfail=%lu  uptime=%lus", (unsigned long)ubxBytes,
       (unsigned long)ubxValid, (unsigned long)navPvtCount, (unsigned long)ubxCkFail, (unsigned long)(now / 1000));
}

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void handleSerialLine(char* line, uint32_t now) {
  static const struct { const char* name; uint8_t cmd; } textCmds[] = {
      {"ARM", T::CMD_ARM}, {"DISARM", T::CMD_DISARM}, {"RECORD", T::CMD_START_RECORDING},
      {"STOP", T::CMD_STOP_RECORDING}, {"CLEAR", T::CMD_CLEAR_FLASH},
      {"CALIBRATE_IMU", T::CMD_CALIBRATE_IMU}, {"CALIBRATE_BARO", T::CMD_CALIBRATE_BAROMETER},
      {"5VON", T::CMD_5V_ON}, {"5VOFF", T::CMD_5V_OFF}, {"MUTE", T::CMD_BUZZER_MUTE},
      {"UNMUTE", T::CMD_BUZZER_UNMUTE}, {"DVRTEST", T::CMD_DVR_TRIGGER},
  };
  static const char* results[] = {"OK", "REFUSED", "IGNORED", "UNKNOWN", "LOCKED (in flight)"};

  if (strncmp(line, "TX:", 3) == 0) {  // binary command packet, same as the radio
    uint8_t buf[T::COMMAND_PACKET_SIZE];
    const char* hex = line + 3;
    if (strlen(hex) != 2 * sizeof buf) { logf("# BAD TX"); return; }
    for (size_t i = 0; i < sizeof buf; i++) {
      int hi = hexNibble(hex[2 * i]), lo = hexNibble(hex[2 * i + 1]);
      if (hi < 0 || lo < 0) { logf("# BAD TX"); return; }
      buf[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    T::CommandData c;
    if (!T::parseCommand(buf, sizeof buf, c)) { logf("# BAD TX (crc/version)"); return; }
    sendAck(c.sequence, c.command, handleCommand(c.command, c.param, now), false);
    return;
  }

  for (char* p = line; *p; p++) *p = static_cast<char>(toupper(*p));
  for (auto& t : textCmds) {
    if (strcmp(line, t.name) == 0) {
      T::AckResult r = handleCommand(t.cmd, 0, now);
      logf("# %s: %s", t.name, results[r]);
      return;
    }
  }
  if (strcmp(line, "PING") == 0)        logf("# FC PONG v%u", T::PROTOCOL_VERSION);
  else if (strcmp(line, "STATUS") == 0) printStatus(now);
  else if (strcmp(line, "DUMP") == 0)   dumpLog();
  else if (strncmp(line, "DUMP ", 5) == 0) dumpLog(strtoul(line + 5, nullptr, 10));  // resume from byte offset
  else if (strcmp(line, "RAWON") == 0)  { rawStream = true; logf("# raw stream ON"); }
  else if (strcmp(line, "LOG") == 0)    replayConsoleLog();
  else if (strcmp(line, "RAWOFF") == 0) { rawStream = false; logf("# raw stream OFF"); }
  else logf("# Commands: PING STATUS ARM DISARM RECORD STOP DUMP CLEAR CALIBRATE_IMU CALIBRATE_BARO "
            "5VON 5VOFF MUTE UNMUTE DVRTEST RAWON RAWOFF, or TX:<hex>");
}

void checkSerialCommands(uint32_t now) {
  static char buf[48];
  static uint8_t len = 0;
  int budget = 64;
  while (Serial.available() > 0 && budget-- > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; handleSerialLine(buf, now); len = 0; }
    } else if (len < sizeof buf - 1) {
      buf[len++] = c;
    }
  }
}

// ============================================================== LEDs
// 1: system/phase  2: GPS  3: sensors+log  4: radio. Off in flight to save
// power; a short white strobe every 2 s once landed to help find it at dusk.
uint32_t lastLedMs = 0, lastLedHash = 0;

void updateLeds(uint32_t now) {
  if (now - lastLedMs < 50) return;
  lastLedMs = now;
  const uint32_t OFF = 0, GREEN = pixels.Color(0, 200, 0), AMBER = pixels.Color(255, 110, 0),
                 RED = pixels.Color(220, 0, 0), BLUE = pixels.Color(0, 70, 255),
                 PURPLE = pixels.Color(150, 0, 220), WHITE = pixels.Color(255, 255, 255);
  bool blink = (now % 500) < 250;
  uint32_t c[LED_COUNT] = {OFF, OFF, OFF, OFF};
  uint8_t ph = flight.phase();

  if (flight.inFlight()) {
    // all off
  } else if (ph == T::PHASE_LANDED) {
    if (now % 2000 < 60) for (auto& x : c) x = WHITE;
  } else {
    c[0] = ph == T::PHASE_ARMED ? (blink ? RED : OFF) : GREEN;
    c[1] = !s.gpsOK ? AMBER : s.gpsFix ? BLUE : s.sats ? PURPLE : RED;
    bool sensorFault = s.fiveV && (!s.imuOK || !s.baroOK);
    c[2] = !s.flashOK ? AMBER : sensorFault ? (blink ? AMBER : OFF) : s.recording ? (blink ? RED : OFF) : OFF;
    c[3] = s.loraOK ? GREEN : AMBER;
  }

  uint32_t hash = c[0] ^ (c[1] * 3) ^ (c[2] * 7) ^ (c[3] * 13);
  if (hash == lastLedHash) return;  // only push to the LEDs when something changed
  lastLedHash = hash;
  for (uint8_t i = 0; i < LED_COUNT; i++) pixels.setPixelColor(i, c[i]);
  pixels.show();
}

void updateBuzzerBackground(uint32_t now) {
  uint8_t ph = flight.phase();
  if (flight.inFlight()) backgroundSilent();
  else if (ph == T::PHASE_LANDED) {
    if (now - landedAtMs >= BEACON_AFTER_LANDING_MS) background(BG_BEACON); else backgroundSilent();
  } else if (s.fiveV && (!s.imuOK || !s.baroOK)) background(BG_FAULT);
  else if (ph == T::PHASE_ARMED) background(BG_ARMED);
  else background(BG_IDLE);
}

// ============================================================== setup
bool bootWasWatchdog = false, bootWasBrownout = false;
const char* bootReason = "unknown";
uint32_t bootCheckpoint = 0;

void setup() {
  RP2040::resetReason_t reason = rp2040.getResetReason();
  bootWasWatchdog = reason == RP2040::WDT_RESET;
  // The RP2040 can't tell a brownout from plugging in: both are a power-on reset.
  bootReason = reason == RP2040::WDT_RESET ? "WATCHDOG" : reason == RP2040::SOFT_RESET ? "software (upload/reboot)" :
               reason == RP2040::PWRON_RESET ? "POWER-ON (plug-in or brownout)" :
               reason == RP2040::RUN_PIN_RESET ? "reset pin" : reason == RP2040::DEBUG_RESET ? "debugger" : "unknown";

  bool scratchValid = watchdog_hw->scratch[1] == SCRATCH_MAGIC;
  uint32_t saved = watchdog_hw->scratch[2];
  bootCheckpoint = scratchValid ? watchdog_hw->scratch[0] : 0;
  uint8_t resumePhase = T::PHASE_IDLE, resumeFlags = 0;
  uint32_t resumeFlightMs = 0;
  float resumeGroundPa = 0;
  if (scratchValid && (reason == RP2040::WDT_RESET || reason == RP2040::SOFT_RESET)) {
    resumePhase = saved & 0x0F;
    resumeFlags = saved & 0xF0;
    resumeFlightMs = (saved >> 8) * 100UL;
    uint32_t g = watchdog_hw->scratch[3];
    memcpy(&resumeGroundPa, &g, 4);
  }

  // Power the camera rail straight back up if we were flying, before anything slow.
  bool fastResume = resumePhase >= T::PHASE_ARMED && resumePhase <= T::PHASE_LANDED;
  pinMode(PIN_5V_EN, OUTPUT);
  digitalWrite(PIN_5V_EN, fastResume && (resumeFlags & PF_5V) ? HIGH : LOW);
  pinMode(PIN_DVR, INPUT);
  pinMode(PIN_GPIO1_HIGH, OUTPUT);
  digitalWrite(PIN_GPIO1_HIGH, HIGH);
  pinMode(PIN_LORA_EN, OUTPUT);
  digitalWrite(PIN_LORA_EN, HIGH);
  pinMode(PIN_BUZZER, OUTPUT);
  analogWriteFreq(BUZZER_FREQ_HZ);
  pixels.begin();
  pixels.setBrightness(LED_BRIGHTNESS);
  pixels.clear();
  pixels.show();

  Serial.begin(115200);

  Wire.setSDA(PIN_SDA);
  Wire.setSCL(PIN_SCL);
  Wire.begin();
  Wire.setTimeout(25, true);   // no I2C call can hang (longest real transfer, a 128 B EEPROM page, is ~12 ms)

  s.flashOK = logBegin();
  logf("# EEPROM %s, log at %lu", s.flashOK ? "OK" : "NOT FOUND", (unsigned long)logOffset);

  // A brownout wipes the scratch registers - fall back to the EEPROM copy,
  // but only for in-flight phases (never re-arm by surprise on the bench).
  if (!fastResume && s.flashOK) {
    uint8_t ph, fl;
    float g;
    if (loadFlightState(ph, fl, g) && ph >= T::PHASE_BOOST && ph <= T::PHASE_CHUTE) {
      resumePhase = ph;
      resumeFlags = fl;
      resumeGroundPa = g;
      resumeFlightMs = 0;  // unknown after a power loss
      fastResume = true;
      bootWasBrownout = true;  // power was lost mid-flight
      digitalWrite(PIN_5V_EN, (fl & PF_5V) ? HIGH : LOW);
    }
  }

  initFuelGauge();

  Serial1.setFIFOSize(512);
  Serial1.setTX(PIN_GPS_TX);
  Serial1.setRX(PIN_GPS_RX);
  Serial1.begin(GPS_BAUD);
  if (!fastResume) {
    delay(500);
    configureGPS();  // GPS keeps this config while powered, so skip it on a warm restart
  }

  setupRadio();

  uint32_t now = millis();
  if (fastResume) {
    s.warmRestart = true;
    s.muted = resumeFlags & PF_MUTED;
    if (resumeFlags & PF_5V) {
      s.fiveV = false;      // let setFiveV() do the full power-up path
      setFiveV(true, now);
    }
    s.groundPa = resumeGroundPa > 1000.0f ? resumeGroundPa : 0.0f;
    flight.restore(static_cast<T::FlightPhase>(resumePhase), resumeFlightMs, now);
    if (resumePhase == T::PHASE_LANDED) landedAtMs = now;
    if ((resumeFlags & PF_RECORDING) && s.flashOK) {
      s.recording = true;
    }
    dvrWanted = resumeFlags & PF_DVR;
    if (resumePhase == T::PHASE_IDLE && (s.recording || dvrWanted)) manualSessionMs = now;  // keep the timeout
    dvrRecording = false;   // the camera lost power during the reset; press record again once it boots
    logf("# WARM RESTART into phase %u", resumePhase);
  } else {
    beep(BEEP_BOOT);
    for (uint8_t i = 0; i < LED_COUNT; i++) pixels.setPixelColor(i, s.loraOK ? pixels.Color(0, 200, 0) : pixels.Color(255, 110, 0));
    pixels.show();
  }

  logf("# Fireball FC ready (protocol v%u). Reset: %s%s", T::PROTOCOL_VERSION, bootReason,
       fastResume ? " - resumed flight state" : "");
  if (bootWasWatchdog) logf("# Watchdog fired at checkpoint %lu", (unsigned long)bootCheckpoint);
  reportLastCrumb();
  crumb(CR_BOOT);

  rp2040.wdt_begin(WATCHDOG_MS);
}

// ============================================================== loop
void loop() {
  static uint32_t lastFastTx = 0, lastOrientTx = 0, lastStatusTx = 0;
  static uint32_t lastFastLog = 0, lastOrientLog = 0, lastStatusLog = 0, lastGpsNag = 0;
  static uint32_t loopStartMs = millis();
  static bool bootAlertsSent = false, hadFix = false;

  uint32_t now = millis();
  uint32_t tickStart = now;
  checkpoint(CP_LOOP);

  // A laptop just opened the USB port: replay the console so boot messages show.
  static bool hostWas = false;
  static uint32_t hostAt = 0;
  bool host = Serial.dtr();
  if (host && !hostWas) hostAt = now | 1;
  hostWas = host;
  if (hostAt && now - hostAt >= 300) {
    hostAt = 0;
    if (!flight.inFlight()) replayConsoleLog();
  }

  checkSerialCommands(now);
  checkRadioCommands(now);

  checkpoint(CP_GPS);
  updateGPS(now);
  checkpoint(CP_IMU);
  updateIMU(now);
  checkpoint(CP_BARO);
  updateBaro(now);
  checkpoint(CP_POWER);
  updatePower(now);
  if (Wire.getTimeoutFlag()) {
    Wire.clearTimeoutFlag();
    sendAlert(T::ALERT_I2C_BUS_RECOVERED, T::ALERT_WARNING, "I2C bus hang auto-recovered");
  }

  checkpoint(CP_FLIGHT);
  flight.update(now);
  T::EventData ev;
  while (flight.takeEvent(ev)) onFlightEvent(ev, now);

  checkpoint(CP_RECORDING);
  updateRecording(now);
  serviceDvr(now);
  checkRadioStuck(now);
  persistToScratch(now);

  checkpoint(CP_UI);
  if (s.gpsFix && !hadFix && !flight.inFlight()) beep(BEEP_GPS);
  hadFix = s.gpsFix;
  updateBuzzerBackground(now);
  updateBuzzer(now);
  updateLeds(now);

  // One-time alerts once the radio has had a moment to settle
  if (!bootAlertsSent && now - loopStartMs >= 2000) {
    bootAlertsSent = true;
    char msg[T::ALERT_MESSAGE_LEN];
    if (s.warmRestart) {
      snprintf(msg, sizeof msg, "resumed flight, cp=%lu", (unsigned long)bootCheckpoint);
      sendAlert(T::ALERT_WARM_RESTART, T::ALERT_CRITICAL, msg);
    } else if (bootWasWatchdog) {
      snprintf(msg, sizeof msg, "watchdog reboot, cp=%lu", (unsigned long)bootCheckpoint);
      sendAlert(T::ALERT_WATCHDOG_REBOOT, T::ALERT_CRITICAL, msg);
    }
    if (bootWasBrownout) sendAlert(T::ALERT_BROWNOUT_REBOOT, T::ALERT_CRITICAL, "power lost in flight - resumed");
    if (s.fiveV && (!s.imuOK || !s.baroOK)) {
      snprintf(msg, sizeof msg, "sensor fault: imu=%d baro=%d", s.imuOK, s.baroOK);
      sendAlert(T::ALERT_SENSOR_FAULT, T::ALERT_CRITICAL, msg);
    }
  }

  // ---- flight log ----
  const Rates& r = RATES[flight.phase() < 7 ? flight.phase() : 0];
  uint8_t pkt[T::MAX_PACKET_SIZE];
  if (s.recording) {
    if (r.fastLog && now - lastFastLog >= r.fastLog) {
      lastFastLog = now;
      logPacket(pkt, buildFast(pkt, seqFastLog++, now), now);
    }
    if (r.orientLog && s.imuOK && now - lastOrientLog >= r.orientLog) {
      lastOrientLog = now;
      logPacket(pkt, buildOrientation(pkt, seqOrientLog++, now), now);
    }
    if (r.statusLog && now - lastStatusLog >= r.statusLog) {
      lastStatusLog = now;
      logPacket(pkt, buildStatus(pkt, seqStatusLog++, now), now);
    }
  }

  // ---- telemetry: at most one packet per loop, most important first ----
  if (now - loopStartMs >= 1500 && radioReady(now)) {
    if (eventCount) {
      QueuedEvent& e = eventQueue[eventHead];
      if (transmit(e.buf, T::EVENT_PACKET_SIZE) && --e.sendsLeft == 0) {
        eventHead = (eventHead + 1) % 4;
        eventCount--;
      }
    } else if (r.fastTx && now - lastFastTx >= r.fastTx) {
      if (transmit(pkt, buildFast(pkt, seqFast, now))) { lastFastTx = now; seqFast++; }
    } else if (r.orientTx && s.imuOK && now - lastOrientTx >= r.orientTx) {
      if (transmit(pkt, buildOrientation(pkt, seqOrient, now))) { lastOrientTx = now; seqOrient++; }
    } else if (r.statusTx && now - lastStatusTx >= r.statusTx) {
      if (transmit(pkt, buildStatus(pkt, seqStatus, now))) { lastStatusTx = now; seqStatus++; }
    }
  }

  if (!flight.inFlight() && now - lastGpsNag >= 10000) {
    lastGpsNag = now;
    if (ubxBytes < 10) logf("# GPS: no data (check GPS wiring on GPIO12/13, 115200 baud)");
    else if (ubxValid == 0) logf("# GPS: data but no valid UBX (baud mismatch / noise), %lu checksum fails", (unsigned long)ubxCkFail);
    else if (!s.gpsFix) logf("# GPS: link OK, %u sats, fix type %u, accuracy %lu m - no usable fix yet", s.sats, gpsFixType, (unsigned long)gpsHAccM);
  }

  rp2040.wdt_reset();

  // Sleep out the rest of the tick (delay() = sleep_ms(): the core idles in WFE).
  uint32_t tick = flight.armedOrFlying() ? TICK_ACTIVE_MS : TICK_IDLE_MS;
  // Sleep in 2 ms steps so the radio is back in receive within ~2 ms of a
  // transmission ending: the ground station sends commands ~30 ms after our
  // packets end, and RadioHead leaves the radio idle after TX.
  for (;;) {
    if (s.loraOK && rf95.mode() == RHGenericDriver::RHModeIdle) rf95.setModeRx();
    uint32_t spent = millis() - tickStart;
    if (spent >= tick) break;
    delay(tick - spent < 2 ? tick - spent : 2);
  }
}
