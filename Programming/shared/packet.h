#ifndef PACKET_H
#define PACKET_H

// Rocket <-> ground station wire protocol. Every packet:
//   [0]=0xA5 [1]=0x5A [2]=PROTOCOL_VERSION [3]=type [4..5]=sequence ... [n-2..n-1]=CRC16
// All multi-byte fields are little-endian. The same bytes go over LoRa, into
// the EEPROM flight log, and over USB serial as hex lines.
//
// Version 2 changes (vs 1):
//   - FAST altitude is now DECIMETRES (int16 = +/-3276 m). v1 used centimetres
//     which overflowed at 327 m - PRS2's simulated apogee is 621 m.
//   - FAST gained flight phase, extra flags, vertical speed (40 -> 44 bytes).
//   - New EVENT packet (24 bytes), sent/logged on every flight-phase change.
//   - New ARM / DISARM commands.

#include <stdint.h>
#include <stddef.h>

namespace Telemetry {

constexpr uint8_t MAGIC_0 = 0xA5;
constexpr uint8_t MAGIC_1 = 0x5A;
constexpr uint8_t PROTOCOL_VERSION = 2;

enum PacketType : uint8_t {
    PACKET_FAST        = 0x01,
    PACKET_STATUS      = 0x02,
    PACKET_ORIENTATION = 0x03,
    PACKET_COMMAND     = 0x04,
    PACKET_ACK         = 0x05,
    PACKET_ALERT       = 0x06,
    PACKET_EVENT       = 0x07
};

// FAST/STATUS "status" byte
constexpr uint8_t STATUS_RECORDING = 1 << 0;
constexpr uint8_t STATUS_5V_ACTIVE = 1 << 1;
constexpr uint8_t STATUS_GPS_FIX   = 1 << 2;
constexpr uint8_t STATUS_GPS_OK    = 1 << 3;
constexpr uint8_t STATUS_BARO_OK   = 1 << 4;
constexpr uint8_t STATUS_IMU_OK    = 1 << 5;
constexpr uint8_t STATUS_FLASH_OK  = 1 << 6;
constexpr uint8_t STATUS_LORA_OK   = 1 << 7;

// FAST "flags2" byte
constexpr uint8_t FLAG2_FUEL_GAUGE_OK = 1 << 0;
constexpr uint8_t FLAG2_ARMED         = 1 << 1;  // launch detection active
constexpr uint8_t FLAG2_BUZZER_MUTED  = 1 << 2;
constexpr uint8_t FLAG2_WARM_RESTART  = 1 << 3;  // FC rebooted mid-flight and resumed
constexpr uint8_t FLAG2_LOG_FULL      = 1 << 4;
constexpr uint8_t FLAG2_CAMERA_REC    = 1 << 5;  // FC believes the camera is recording
constexpr uint8_t FLAG2_DVR_CONFIRMED = 1 << 6;  // operator confirmed the DVR light is blinking

// Flight phases (FAST.phase, EVENT.phase)
enum FlightPhase : uint8_t {
    PHASE_IDLE    = 0,  // disarmed, sensors powered down, low power
    PHASE_ARMED   = 1,  // on the pad, waiting for launch
    PHASE_BOOST   = 2,  // motor burning
    PHASE_COAST   = 3,  // motor burnt out, still climbing
    PHASE_DESCENT = 4,  // past apogee, waiting for chute
    PHASE_CHUTE   = 5,  // chute deployment shock seen
    PHASE_LANDED  = 6
};

// EVENT.reason - which detector fired
enum EventReason : uint8_t {
    REASON_ACCEL   = 0,  // accelerometer pattern (the primary detectors)
    REASON_BARO    = 1,  // barometer backup
    REASON_TIMEOUT = 2,  // safety timer
    REASON_COMMAND = 3,  // ground command (arm/disarm)
    REASON_ABORT   = 4   // false launch - returned to ARMED
};

constexpr size_t FAST_PACKET_SIZE        = 44;
constexpr size_t STATUS_PACKET_SIZE      = 32;
constexpr size_t ORIENTATION_PACKET_SIZE = 22;
constexpr size_t COMMAND_PACKET_SIZE     = 14;
constexpr size_t ACK_PACKET_SIZE         = 12;
constexpr size_t ALERT_MESSAGE_LEN       = 32;
constexpr size_t ALERT_PACKET_SIZE       = 10 + 2 + ALERT_MESSAGE_LEN + 2;
constexpr size_t EVENT_PACKET_SIZE       = 24;
constexpr size_t MAX_PACKET_SIZE         = ALERT_PACKET_SIZE;

enum CommandId : uint8_t {
    CMD_CLEAR_FLASH         = 0x01,
    CMD_START_RECORDING     = 0x02,
    CMD_STOP_RECORDING      = 0x03,
    CMD_CALIBRATE_IMU       = 0x04,
    CMD_CALIBRATE_BAROMETER = 0x05,
    CMD_5V_ON               = 0x07,
    CMD_5V_OFF              = 0x08,
    CMD_BUZZER_MUTE         = 0x09,
    CMD_BUZZER_UNMUTE       = 0x0A,
    CMD_DVR_TRIGGER         = 0x0B,
    CMD_ARM                 = 0x0C,
    CMD_DISARM              = 0x0D,
    CMD_DVR_STATE           = 0x0E   // param: 1 = DVR light blinking (recording), 0 = not
};

enum AckResult : uint8_t {
    ACK_APPLIED = 0,
    ACK_REFUSED = 1,
    ACK_IGNORED = 2,
    ACK_UNKNOWN = 3,
    ACK_LOCKED  = 4   // refused because the rocket is in flight
};

enum AlertSeverity : uint8_t {
    ALERT_INFO     = 0,
    ALERT_WARNING  = 1,
    ALERT_CRITICAL = 2
};

enum AlertCode : uint8_t {
    ALERT_SENSOR_FAULT           = 1,
    ALERT_FLASH_FULL             = 2,
    ALERT_I2C_BUS_RECOVERED      = 3,
    ALERT_WATCHDOG_REBOOT        = 4,
    ALERT_RECORDING_AUTO_STOPPED = 5,
    ALERT_BROWNOUT_REBOOT        = 6,
    ALERT_RADIO_STUCK_RECOVERED  = 7,
    ALERT_WARM_RESTART           = 8
};

struct FastData {
    int32_t latitude_e6;
    int32_t longitude_e6;
    int16_t altitude_dm;      // AGL, decimetres
    int16_t accel_x_mg;
    int16_t accel_y_mg;
    int16_t accel_z_mg;
    int16_t gyro_x_cdeg;      // centi-deg/s
    int16_t gyro_y_cdeg;
    int16_t gyro_z_cdeg;
    uint32_t pressure_pa;
    uint8_t status;
    uint8_t gps_satellites;
    uint8_t phase;
    uint8_t flags2;
    int16_t vspeed_dms;       // vertical speed, decimetres/s (+ = up)
};

struct StatusData {
    uint16_t battery_mv;
    uint16_t flash_percent;
    int8_t lora_rssi;         // filled in by the ground station
    int8_t lora_snr;
    uint8_t gps_satellites;
    uint8_t status;
    uint32_t flash_bytes_written;
    uint32_t flash_errors;
    uint32_t gps_unix_time;
};

struct OrientationData {
    int16_t quat_w;
    int16_t quat_x;
    int16_t quat_y;
    int16_t quat_z;
    uint8_t calibration;
    uint8_t reserved;
};

struct CommandData {
    uint16_t sequence;
    uint8_t command;
    uint32_t param;
};

struct AckData {
    uint16_t acked_sequence;
    uint8_t acked_command;
    uint8_t result;
};

struct AlertData {
    uint8_t code;
    uint8_t severity;
    char message[ALERT_MESSAGE_LEN];
};

struct EventData {
    uint8_t phase;            // the phase just entered
    uint8_t reason;           // EventReason
    int16_t altitude_dm;
    int16_t max_altitude_dm;
    uint16_t peak_accel_cg;   // peak |accel| this flight, centi-g
    int16_t vspeed_dms;
    uint16_t flight_time_ds;  // since launch, deciseconds (0 before launch)
};

// ---------------------------------------------------------------- helpers

inline void writeU16(uint8_t* b, size_t& i, uint16_t v) { b[i++] = v & 0xFF; b[i++] = (v >> 8) & 0xFF; }
inline void writeI16(uint8_t* b, size_t& i, int16_t v) { writeU16(b, i, static_cast<uint16_t>(v)); }
inline void writeU32(uint8_t* b, size_t& i, uint32_t v) {
    b[i++] = v & 0xFF; b[i++] = (v >> 8) & 0xFF; b[i++] = (v >> 16) & 0xFF; b[i++] = (v >> 24) & 0xFF;
}
inline void writeI32(uint8_t* b, size_t& i, int32_t v) { writeU32(b, i, static_cast<uint32_t>(v)); }

inline uint16_t readU16(const uint8_t* b, size_t o) {
    return static_cast<uint16_t>(b[o] | (static_cast<uint16_t>(b[o + 1]) << 8));
}
inline uint32_t readU32(const uint8_t* b, size_t o) {
    return static_cast<uint32_t>(b[o]) | (static_cast<uint32_t>(b[o + 1]) << 8) |
           (static_cast<uint32_t>(b[o + 2]) << 16) | (static_cast<uint32_t>(b[o + 3]) << 24);
}

inline uint16_t crc16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

inline void writeHeader(uint8_t* b, size_t& i, PacketType type, uint16_t sequence) {
    b[i++] = MAGIC_0;
    b[i++] = MAGIC_1;
    b[i++] = PROTOCOL_VERSION;
    b[i++] = type;
    writeU16(b, i, sequence);
}

inline size_t finish(uint8_t* b, size_t i) {
    uint16_t crc = crc16(b, i);
    writeU16(b, i, crc);
    return i;
}

// Expected total length for a packet type, 0 if unknown.
inline size_t packetSize(uint8_t type) {
    switch (type) {
        case PACKET_FAST:        return FAST_PACKET_SIZE;
        case PACKET_STATUS:      return STATUS_PACKET_SIZE;
        case PACKET_ORIENTATION: return ORIENTATION_PACKET_SIZE;
        case PACKET_COMMAND:     return COMMAND_PACKET_SIZE;
        case PACKET_ACK:         return ACK_PACKET_SIZE;
        case PACKET_ALERT:       return ALERT_PACKET_SIZE;
        case PACKET_EVENT:       return EVENT_PACKET_SIZE;
        default:                 return 0;
    }
}

// True if buffer holds one complete, CRC-valid packet of the current version.
inline bool validPacket(const uint8_t* b, size_t length) {
    if (length < 6 || b[0] != MAGIC_0 || b[1] != MAGIC_1 || b[2] != PROTOCOL_VERSION) return false;
    if (packetSize(b[3]) != length) return false;
    return crc16(b, length - 2) == readU16(b, length - 2);
}

// ---------------------------------------------------------------- serializers

inline size_t serializeFast(const FastData& d, uint16_t seq, uint32_t ts, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_FAST, seq);
    writeU32(b, i, ts);
    writeI32(b, i, d.latitude_e6);
    writeI32(b, i, d.longitude_e6);
    writeI16(b, i, d.altitude_dm);
    writeI16(b, i, d.accel_x_mg);
    writeI16(b, i, d.accel_y_mg);
    writeI16(b, i, d.accel_z_mg);
    writeI16(b, i, d.gyro_x_cdeg);
    writeI16(b, i, d.gyro_y_cdeg);
    writeI16(b, i, d.gyro_z_cdeg);
    writeU32(b, i, d.pressure_pa);
    b[i++] = d.status;
    b[i++] = d.gps_satellites;
    b[i++] = d.phase;
    b[i++] = d.flags2;
    writeI16(b, i, d.vspeed_dms);
    return finish(b, i);  // 44
}

inline size_t serializeStatus(const StatusData& d, uint16_t seq, uint32_t ts, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_STATUS, seq);
    writeU32(b, i, ts);
    writeU16(b, i, d.battery_mv);
    writeU16(b, i, d.flash_percent);
    b[i++] = static_cast<uint8_t>(d.lora_rssi);
    b[i++] = static_cast<uint8_t>(d.lora_snr);
    b[i++] = d.gps_satellites;
    b[i++] = d.status;
    writeU32(b, i, d.flash_bytes_written);
    writeU32(b, i, d.flash_errors);
    writeU32(b, i, d.gps_unix_time);
    return finish(b, i);  // 32
}

inline size_t serializeOrientation(const OrientationData& d, uint16_t seq, uint32_t ts, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_ORIENTATION, seq);
    writeU32(b, i, ts);
    writeI16(b, i, d.quat_w);
    writeI16(b, i, d.quat_x);
    writeI16(b, i, d.quat_y);
    writeI16(b, i, d.quat_z);
    b[i++] = d.calibration;
    b[i++] = d.reserved;
    return finish(b, i);  // 22
}

inline size_t serializeCommand(const CommandData& d, uint16_t seq, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_COMMAND, seq);
    b[i++] = d.command;
    b[i++] = 0;
    writeU32(b, i, d.param);
    return finish(b, i);  // 14
}

inline bool parseCommand(const uint8_t* b, size_t length, CommandData& out) {
    if (!validPacket(b, length) || b[3] != PACKET_COMMAND) return false;
    out.sequence = readU16(b, 4);
    out.command = b[6];
    out.param = readU32(b, 8);
    return true;
}

inline size_t serializeAck(const AckData& d, uint16_t seq, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_ACK, seq);
    writeU16(b, i, d.acked_sequence);
    b[i++] = d.acked_command;
    b[i++] = d.result;
    return finish(b, i);  // 12
}

inline size_t serializeAlert(const AlertData& d, uint16_t seq, uint32_t ts, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_ALERT, seq);
    writeU32(b, i, ts);
    b[i++] = d.code;
    b[i++] = d.severity;
    for (size_t m = 0; m < ALERT_MESSAGE_LEN; m++) b[i++] = static_cast<uint8_t>(d.message[m]);
    return finish(b, i);  // 46
}

inline size_t serializeEvent(const EventData& d, uint16_t seq, uint32_t ts, uint8_t* b) {
    size_t i = 0;
    writeHeader(b, i, PACKET_EVENT, seq);
    writeU32(b, i, ts);
    b[i++] = d.phase;
    b[i++] = d.reason;
    writeI16(b, i, d.altitude_dm);
    writeI16(b, i, d.max_altitude_dm);
    writeU16(b, i, d.peak_accel_cg);
    writeI16(b, i, d.vspeed_dms);
    writeU16(b, i, d.flight_time_ds);
    return finish(b, i);  // 24
}

}  // namespace Telemetry

#endif
