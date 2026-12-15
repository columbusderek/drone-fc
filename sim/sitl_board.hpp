// SITL "board": implements the hal:: interfaces on top of the quad model, so the simulator's
// loop has the same shape as the real one (read IMU, RC, RPM -> FlightController::step() ->
// write motors -> log).
#pragma once

#include <cstdio>

#include "hal/hal.hpp"
#include "quad_model.hpp"

namespace sim {

// The pilot's sticks, as an FS-i6 would send them.
struct Sticks {
    float roll = 0, pitch = 0, yaw = 0;  // -1..1
    float throttle = 0;                  // 0..1
    bool arm = false;
    bool angle_mode = true;
};

class SitlBoard : public hal::Clock,
                  public hal::Imu,
                  public hal::RcReceiver,
                  public hal::MotorOutput,
                  public hal::PowerMonitor {
public:
    static constexpr uint32_t kLoopHz = 2000;
    static constexpr int kPhysicsSubsteps = 4;   // physics at 8 kHz
    static constexpr uint32_t kIbusPeriodUs = 7000;

    explicit SitlBoard(QuadModel& model) : model_(model) {}

    // Advance the world by one control period with the last motor command.
    void advance() {
        const float dt = 1.0f / (kLoopHz * kPhysicsSubsteps);
        for (int i = 0; i < kPhysicsSubsteps; ++i) model_.step(dt, cmd_);
        now_us_ += 1000000u / kLoopHz;
        if (!imu_frozen) {
            ++imu_seq_;
            last_imu_ = model_.imu();
        }
        if (overrunning) overruns_ = static_cast<uint16_t>(overruns_ + (overruns_ < 0xFFFF));
        else overruns_ = 0;
        // i-BUS: a new frame every 7 ms while the link is up.
        if (rc_link_up && now_us_ - last_frame_us_ >= kIbusPeriodUs) {
            last_frame_us_ = now_us_;
            encode(sticks, frame_);
            frame_.t_us = now_us_;
            have_frame_ = true;
        }
    }

    // hal::Clock
    uint32_t now_us() override { return now_us_; }
    // hal::Imu
    bool init() override { return true; }
    bool read(hal::ImuSample& out) override {
        // A frozen IMU (bus hang, chip reset) keeps returning its last sample with the same seq.
        const ImuReading& r = last_imu_;
        out.gyro = r.gyro;
        if (gyro_saturated) out.gyro.x = 34.9f;   // stuck at full scale (+2000 dps)
        out.accel = r.accel;
        out.t_us = now_us_;
        out.seq = imu_seq_;
        out.temp_c = 30.0f;
        return true;
    }
    // hal::RcReceiver
    bool latest(fc::RcFrame& out) override {
        if (!have_frame_) return false;
        out = frame_;
        return true;
    }
    // hal::MotorOutput
    void write(const float cmd[4]) override {
        for (int i = 0; i < 4; ++i) cmd_[i] = cmd[i];
    }
    void stop() override {
        for (float& c : cmd_) c = 0.0f;
    }
    bool rpm_hz(float out_hz[4]) override {
        model_.rpm_hz(out_hz);
        return true;
    }
    // hal::PowerMonitor
    float battery_v() override { return model_.battery_v(); }
    float current_a() override { return -1.0f; }

    Sticks sticks;
    bool rc_link_up = true;
    // Fault injection.
    bool imu_frozen = false;       // no new IMU samples
    bool gyro_saturated = false;   // gyro x reads full scale
    bool overrunning = false;      // every loop tick misses its deadline
    uint16_t consecutive_overruns() const { return overruns_; }
    uint32_t last_frame_us() const { return last_frame_us_; }
    const float* motor_cmd() const { return cmd_; }

private:
    static uint16_t us(float v01) { return static_cast<uint16_t>(1000.0f + 1000.0f * fc::clampf(v01, 0, 1) + 0.5f); }
    static uint16_t us_pm(float v) { return us(0.5f + 0.5f * v); }
    static void encode(const Sticks& s, fc::RcFrame& f) {
        f.count = 10;
        for (int i = 0; i < 10; ++i) f.ch[i] = 1500;
        f.ch[0] = us_pm(s.roll);
        f.ch[1] = us_pm(s.pitch);
        f.ch[2] = us(s.throttle);
        f.ch[3] = us_pm(s.yaw);
        f.ch[4] = s.arm ? 2000 : 1000;
        f.ch[5] = s.angle_mode ? 2000 : 1000;
    }

    QuadModel& model_;
    float cmd_[4] = {0, 0, 0, 0};
    uint32_t now_us_ = 0;
    uint32_t imu_seq_ = 0;
    ImuReading last_imu_;
    uint16_t overruns_ = 0;
    uint32_t last_frame_us_ = 0;
    fc::RcFrame frame_;
    bool have_frame_ = false;
};

class FileLogSink : public hal::LogSink {
public:
    explicit FileLogSink(const char* path) { f_ = std::fopen(path, "wb"); }
    ~FileLogSink() override {
        if (f_) std::fclose(f_);
    }
    bool ok() const { return f_ != nullptr; }
    bool write(const void* data, size_t len) override {
        if (!f_ || std::fwrite(data, 1, len, f_) != len) {
            ++dropped_;
            return false;
        }
        return true;
    }
    void flush() override {
        if (f_) std::fflush(f_);
    }
    uint32_t dropped() const override { return dropped_; }

private:
    std::FILE* f_ = nullptr;
    uint32_t dropped_ = 0;
};

}  // namespace sim
