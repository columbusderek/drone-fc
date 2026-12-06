// Hardware abstraction: interfaces only. Each board (sim/, hal/stm32h7/) implements them.
// The board's main loop reads through these, calls fc::FlightController::step(), and writes
// the result back out. No heap, no exceptions; implementations own their buffers.
#pragma once

#include <cstddef>
#include <cstdint>

#include "fc/math.hpp"
#include "fc/rc.hpp"

namespace hal {

// Monotonic microsecond clock (wraps at 2^32 us, about 71 minutes; use unsigned differences).
class Clock {
public:
    virtual ~Clock() = default;
    virtual uint32_t now_us() = 0;
};

struct ImuSample {
    fc::Vec3 gyro;     // rad/s, body FRD (board rotation already applied)
    fc::Vec3 accel;    // m/s^2 specific force, body FRD
    uint32_t t_us = 0;
    uint32_t seq = 0;  // increments per sample; a repeat means no new data
    float temp_c = 0.0f;
};

// BMI088 on SPI1; one sample per data-ready interrupt (2 kHz).
class Imu {
public:
    virtual ~Imu() = default;
    virtual bool init() = 0;
    virtual bool read(ImuSample& out) = 0;  // latest sample; false on bus error
};

struct BaroSample {
    float pressure_pa = 0.0f;
    float temp_c = 0.0f;
    uint32_t t_us = 0;
};

// BMP581 on SPI2.
class Baro {
public:
    virtual ~Baro() = default;
    virtual bool init() = 0;
    virtual bool read(BaroSample& out) = 0;  // false if no new sample
};

struct GpsFix {
    double lat_deg = 0.0, lon_deg = 0.0;
    float alt_msl_m = 0.0f;
    float vel_ned[3] = {0, 0, 0};
    float h_acc_m = 0.0f, v_acc_m = 0.0f;
    uint8_t fix_type = 0;  // 0 none, 2 2D, 3 3D
    uint8_t num_sv = 0;
    uint32_t t_us = 0;
};

// u-blox M10 (UBX over UART at 230400) with its compass on I2C.
class Gps {
public:
    virtual ~Gps() = default;
    virtual bool init() = 0;
    virtual bool read_fix(GpsFix& out) = 0;          // false if no new fix
    virtual bool read_mag(fc::Vec3& gauss_body) = 0;  // false if no new sample
};

// FS-iA6B over i-BUS (UART, 115200, a frame about every 7 ms).
class RcReceiver {
public:
    virtual ~RcReceiver() = default;
    virtual bool init() = 0;
    // Copies the latest complete frame (t_us = arrival time). Returns false if none yet.
    virtual bool latest(fc::RcFrame& out) = 0;
};

// Four motors through the Velox V50A: DShot600, bidirectional for RPM.
// SAFETY: implementations must start with outputs disabled, and stop() must work from any
// context (including fault handlers). See AGENTS.md before wiring an ESC.
class MotorOutput {
public:
    virtual ~MotorOutput() = default;
    virtual bool init() = 0;
    // cmd[i] in 0..1; 0 = DShot 0 (motor stop), otherwise mapped to throttle 48..2047.
    virtual void write(const float cmd[4]) = 0;
    virtual void stop() = 0;  // all motors DShot 0, immediately
    // Mechanical rotation frequency from bidirectional DShot telemetry. False if not valid.
    virtual bool rpm_hz(float out_hz[4]) = 0;
};

// Battery voltage (and current, when the ESC's sensor is wired).
class PowerMonitor {
public:
    virtual ~PowerMonitor() = default;
    virtual float battery_v() = 0;   // <= 0 if not measured
    virtual float current_a() = 0;   // < 0 if not measured
};

// Where log records go: microSD on the board, a file on the PC.
class LogSink {
public:
    virtual ~LogSink() = default;
    // Must not block the control loop; drop and count if full.
    virtual bool write(const void* data, size_t len) = 0;
    virtual void flush() = 0;
    virtual uint32_t dropped() const = 0;
};

}  // namespace hal
