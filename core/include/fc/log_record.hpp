// Binary log format, one record per 2 kHz control step.
//
// File = LogHeader, then LogRecord * N, little-endian, no padding (checked below).
// tools/plot_log.py mirrors this layout: change both together and bump kLogVersion.
// 160 bytes x 2 kHz = 320 kB/s, within what SDMMC on the H7 sustains.
#pragma once

#include <cstddef>
#include <cstdint>

namespace fc {

constexpr uint32_t kLogMagic = 0x4C434644u;  // "DFCL" in little-endian bytes
constexpr uint16_t kLogVersion = 1;

struct LogHeader {
    uint32_t magic = kLogMagic;
    uint16_t version = kLogVersion;
    uint16_t record_size = 0;   // sizeof(LogRecord)
    uint32_t rate_hz = 0;       // records per second
    uint32_t reserved = 0;
    char source[16] = {};       // "sim:hover", "h7", ...
};

enum LogStatusBits : uint16_t {
    kLogArmed = 1u << 0,
    kLogAngleMode = 1u << 1,
    kLogImuCalibrated = 1u << 2,
    kLogRcValid = 1u << 3,
};

#pragma pack(push, 1)
struct LogRecord {
    uint32_t t_us;
    uint16_t status;          // LogStatusBits
    uint16_t failsafe;        // FailsafeFlag bits
    float gyro_raw[3];        // rad/s, body FRD
    float gyro_filt[3];       // rad/s, after RPM notches + low-pass
    float accel[3];           // m/s^2, specific force, body
    float q[4];               // estimated attitude w,x,y,z (body -> NED)
    float rate_sp[3];         // rad/s
    float pid_out[3];         // roll, pitch, yaw demand into the mixer
    float throttle;           // 0..1 collective into the mixer
    float motor[4];           // 0..1 motor command sent to the ESC (0 = stop)
    float motor_hz[4];        // RPM telemetry, mechanical Hz
    float battery_v;
    float step_us;            // measured duration of the previous control step
    float debug[8];           // free use; the simulator stores truth here (see sim/README)
};
#pragma pack(pop)

static_assert(sizeof(LogHeader) == 32, "LogHeader layout changed: update tools/plot_log.py");
static_assert(sizeof(LogRecord) == 160, "LogRecord layout changed: update tools/plot_log.py");
static_assert(offsetof(LogRecord, gyro_raw) == 8, "LogRecord layout");
static_assert(offsetof(LogRecord, debug) == 128, "LogRecord layout");

}  // namespace fc
