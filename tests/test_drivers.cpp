#include <cstring>
#include <initializer_list>

#include "drv/bmi088.hpp"
#include "drv/bmp581.hpp"
#include "drv/ibus.hpp"
#include "test.hpp"

using namespace drv;

// --- i-BUS -------------------------------------------------------------------------------

static int make_ibus(uint8_t out[32], const uint16_t ch[14]) {
    out[0] = 0x20;
    out[1] = 0x40;
    for (int c = 0; c < 14; ++c) {
        out[2 + 2 * c] = static_cast<uint8_t>(ch[c] & 0xFF);
        out[3 + 2 * c] = static_cast<uint8_t>(ch[c] >> 8);
    }
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; ++i) sum = static_cast<uint16_t>(sum - out[i]);
    out[30] = static_cast<uint8_t>(sum & 0xFF);
    out[31] = static_cast<uint8_t>(sum >> 8);
    return 32;
}

static const uint16_t kSticks[14] = {1500, 1510, 1000, 1490, 1000, 2000, 1500,
                                     1500, 1500, 1500, 1500, 1500, 1500, 1500};

TEST(drivers, ibus_decodes_frames) {
    IbusParser p;
    uint8_t f[32];
    make_ibus(f, kSticks);
    uint32_t t = 1000;
    bool done = false;
    for (int i = 0; i < 32; ++i) done = p.feed(f[i], t += 87);  // 87 us per byte at 115200
    CHECK(done);
    CHECK(p.frames() == 1);
    CHECK(p.latest().count == 14);
    CHECK(p.latest().ch[0] == 1500);
    CHECK(p.latest().ch[1] == 1510);
    CHECK(p.latest().ch[2] == 1000);
    CHECK(p.latest().ch[5] == 2000);
    CHECK(p.latest().t_us == t);
    // A second frame 7 ms later.
    t += 7000;
    for (int i = 0; i < 32; ++i) p.feed(f[i], t += 87);
    CHECK(p.frames() == 2);
    CHECK(p.checksum_errors() == 0);
}

TEST(drivers, ibus_rejects_bad_checksum) {
    IbusParser p;
    uint8_t f[32];
    make_ibus(f, kSticks);
    f[10] ^= 0x01;
    uint32_t t = 0;
    for (int i = 0; i < 32; ++i) CHECK(!p.feed(f[i], t += 87));
    CHECK(p.frames() == 0);
    CHECK(p.checksum_errors() == 1);
}

TEST(drivers, ibus_resyncs_after_lost_byte) {
    IbusParser p;
    uint8_t f[32];
    make_ibus(f, kSticks);
    uint32_t t = 0;
    for (int i = 0; i < 32; ++i) {
        if (i == 7) continue;  // byte lost on the wire
        p.feed(f[i], t += 87);
    }
    CHECK(p.frames() == 0);
    // The next frame starts after the inter-frame gap and decodes.
    t += 4500;
    for (int i = 0; i < 32; ++i) p.feed(f[i], t += 87);
    CHECK(p.frames() == 1);
    CHECK(p.latest().ch[1] == 1510);
}

TEST(drivers, ibus_skips_junk_before_header) {
    IbusParser p;
    uint8_t f[32];
    make_ibus(f, kSticks);
    uint32_t t = 0;
    p.feed(0x55, t += 87);
    p.feed(0x20, t += 87);
    p.feed(0x13, t += 87);  // 0x20 not followed by 0x40
    for (int i = 0; i < 32; ++i) p.feed(f[i], t += 87);
    CHECK(p.frames() == 1);
    CHECK(p.sync_errors() == 2);
}

// --- BMI088 ------------------------------------------------------------------------------

namespace {

struct FakeBus : RegBus {
    uint8_t regs[256] = {};
    uint8_t writes[64][2] = {};
    int n_writes = 0;
    bool dead = false;
    uint8_t readback_mask[256];
    uint8_t force_set[256] = {};  // bits that always read 1
    FakeBus() { std::memset(readback_mask, 0xFF, sizeof readback_mask); }
    bool read(uint8_t reg, uint8_t* buf, size_t len) override {
        if (dead) return false;
        for (size_t i = 0; i < len; ++i) buf[i] = regs[(reg + i) & 0xFF];
        return true;
    }
    bool write(uint8_t reg, uint8_t value) override {
        if (dead) return false;
        if (n_writes < 64) {
            writes[n_writes][0] = reg;
            writes[n_writes][1] = value;
            ++n_writes;
        }
        if (value == Bmi088::kSoftResetCmd) return true;  // reset does not change the id
        regs[reg] = static_cast<uint8_t>((value & readback_mask[reg]) | force_set[reg]);
        return true;
    }
    int find_write(uint8_t reg) const {
        for (int i = 0; i < n_writes; ++i)
            if (writes[i][0] == reg) return i;
        return -1;
    }
};

uint32_t g_delay_total = 0;
void fake_delay(uint32_t ms) { g_delay_total += ms; }

struct Chip {
    FakeBus acc, gyro;
    Chip() {
        acc.regs[Bmi088::Acc::kChipId] = Bmi088::Acc::kChipIdValue;
        gyro.regs[Bmi088::Gyro::kChipId] = Bmi088::Gyro::kChipIdValue;
    }
};

}  // namespace

TEST(drivers, bmi088_init_configures_both_parts) {
    Chip c;
    Bmi088 imu;
    g_delay_total = 0;
    CHECK(imu.init(c.acc, c.gyro, &fake_delay) == Bmi088Status::Ok);
    CHECK(g_delay_total >= 40);  // gyro reset 30 ms + accel reset and power-up
    CHECK(c.acc.regs[Bmi088::Acc::kConf] == 0xAC);
    CHECK(c.acc.regs[Bmi088::Acc::kRange] == 0x03);
    CHECK(c.acc.regs[Bmi088::Acc::kPwrCtrl] == 0x04);
    CHECK(c.acc.regs[Bmi088::Acc::kPwrConf] == 0x00);
    CHECK(c.acc.regs[Bmi088::Acc::kIntMapData] == 0x04);
    CHECK(c.gyro.regs[Bmi088::Gyro::kRange] == 0x00);
    CHECK(c.gyro.regs[Bmi088::Gyro::kInt34IoMap] == 0x01);
    CHECK(c.gyro.regs[Bmi088::Gyro::kIntCtrl] == 0x80);
    // Order: soft reset first on each part; the accel is powered before it is configured.
    CHECK(c.gyro.find_write(Bmi088::Gyro::kSoftReset) == 0);
    CHECK(c.acc.find_write(Bmi088::Acc::kSoftReset) == 0);
    CHECK(c.acc.find_write(Bmi088::Acc::kPwrCtrl) < c.acc.find_write(Bmi088::Acc::kConf));
}

TEST(drivers, bmi088_bandwidth_bit7_reads_one) {
    Chip c;
    c.gyro.force_set[Bmi088::Gyro::kBandwidth] = 0x80;
    Bmi088 imu;
    Bmi088Config cfg;
    cfg.gyro_bw = 0x01;
    CHECK(imu.init(c.acc, c.gyro, &fake_delay, cfg) == Bmi088Status::Ok);
    CHECK(c.gyro.regs[Bmi088::Gyro::kBandwidth] == 0x81);
}

TEST(drivers, bmi088_init_reports_faults) {
    Bmi088 imu;
    {
        Chip c;
        c.gyro.dead = true;
        CHECK(imu.init(c.acc, c.gyro, &fake_delay) == Bmi088Status::GyroBus);
    }
    {
        Chip c;
        c.gyro.regs[0] = 0x00;
        CHECK(imu.init(c.acc, c.gyro, &fake_delay) == Bmi088Status::GyroId);
    }
    {
        Chip c;
        c.acc.regs[0] = 0x1F;
        CHECK(imu.init(c.acc, c.gyro, &fake_delay) == Bmi088Status::AccelId);
    }
    {
        Chip c;
        c.acc.readback_mask[Bmi088::Acc::kRange] = 0x00;  // range write does not stick
        CHECK(imu.init(c.acc, c.gyro, &fake_delay) == Bmi088Status::ConfigCheck);
    }
    {
        Chip c;
        c.acc.regs[Bmi088::Acc::kErr] = 0x01;
        CHECK(imu.init(c.acc, c.gyro, &fake_delay) == Bmi088Status::AccelError);
    }
}

TEST(drivers, bmi088_scaling_and_axes) {
    Bmi088 imu;
    Bmi088Config cfg;  // 2000 dps, 24 g, chip up / x forward
    imu.configure_scales(cfg);
    // gyro x = +16384 (1000 dps), y = +16384, z = -16384.
    const uint8_t g[6] = {0x00, 0x40, 0x00, 0x40, 0x00, 0xC0};
    const fc::Vec3 w = imu.gyro(g);
    CHECK_NEAR(w.x, 1000.0f * fc::kDegToRad, 1e-3);
    CHECK_NEAR(w.y, -1000.0f * fc::kDegToRad, 1e-3);  // chip left -> body right
    CHECK_NEAR(w.z, 1000.0f * fc::kDegToRad, 1e-3);   // chip up -> body down
    // Flat and still: chip z reads +1 g (1365.33 LSB at 24 g) -> body z = -g.
    const int16_t one_g = 1365;
    const uint8_t a[6] = {0, 0, 0, 0, static_cast<uint8_t>(one_g & 0xFF),
                          static_cast<uint8_t>(one_g >> 8)};
    const fc::Vec3 f = imu.accel(a);
    CHECK_NEAR(f.x, 0.0f, 1e-6);
    CHECK_NEAR(f.z, -fc::kGravity, 0.01);
    // Other ranges.
    cfg.gyro_range = 0x04;  // 125 dps
    cfg.acc_range = 0x00;   // 3 g
    imu.configure_scales(cfg);
    CHECK_NEAR(imu.gyro_lsb_rad_s() * 32768.0f, 125.0f * fc::kDegToRad, 1e-5);
    CHECK_NEAR(imu.accel_lsb_ms2() * 32768.0f, 3.0f * fc::kGravity, 1e-4);
}

TEST(drivers, bmi088_temperature) {
    const uint8_t t23[2] = {0x00, 0x00};
    const uint8_t t39[2] = {0x10, 0x00};      // 128 * 0.125 + 23
    const uint8_t tneg[2] = {0xFF, 0xE0};     // 2047 -> -1 -> 22.875
    const uint8_t thalf[2] = {0x00, 0x20};    // LSB bit 5 = 1 step
    CHECK_NEAR(Bmi088::temp_c(t23), 23.0f, 1e-6);
    CHECK_NEAR(Bmi088::temp_c(t39), 39.0f, 1e-6);
    CHECK_NEAR(Bmi088::temp_c(tneg), 22.875f, 1e-6);
    CHECK_NEAR(Bmi088::temp_c(thalf), 23.125f, 1e-6);
}

// --- BMP581 ------------------------------------------------------------------------------

namespace {

struct Baro581 : FakeBus {  // a healthy chip, just after its reset
    Baro581() {
        regs[Bmp581::Reg::kChipId] = Bmp581::kChipIdValue;
        regs[Bmp581::Reg::kIntStatus] = 0x10;
        regs[Bmp581::Reg::kStatus] = 0x02;
        regs[Bmp581::Reg::kIntConfig] = 0x30;  // pad drive bits: must survive
        regs[Bmp581::Reg::kOsrEff] = 0x80;
    }
};

void put24(uint8_t* b, int32_t v) {
    for (int i = 0; i < 3; ++i) b[i] = static_cast<uint8_t>((static_cast<uint32_t>(v) >> (8 * i)) & 0xFFu);
}

}  // namespace

TEST(drivers, bmp581_init_sequence) {
    Baro581 b;
    CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::Ok);
    CHECK(b.find_write(Bmp581::Reg::kCmd) == 0);  // reset first
    CHECK(b.regs[Bmp581::Reg::kOsrConfig] == 0x60);  // pressure on, 16x / 1x
    CHECK(b.regs[Bmp581::Reg::kIntConfig] == 0x3A);
    CHECK(b.regs[Bmp581::Reg::kIntSource] == 0x01);
    CHECK(b.regs[Bmp581::Reg::kOdrConfig] == 0xBD);  // deep standby off, 50 Hz, normal
    // Configured in standby, started last.
    CHECK(b.writes[1][0] == Bmp581::Reg::kOdrConfig);
    CHECK(b.writes[1][1] == 0xBC);
    CHECK(b.writes[b.n_writes - 1][0] == Bmp581::Reg::kOdrConfig);
}

TEST(drivers, bmp581_init_reports_faults) {
    { Baro581 b; b.dead = true; CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::NoAnswer); }
    for (int id : {0x00, 0xFF}) {  // nothing on the SPI wires
        Baro581 b;
        b.regs[Bmp581::Reg::kChipId] = static_cast<uint8_t>(id);
        CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::NoAnswer);
    }
    { Baro581 b; b.regs[Bmp581::Reg::kChipId] = 0x60; CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::WrongId); }
    { Baro581 b; b.regs[Bmp581::Reg::kIntStatus] = 0; CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::NotReady); }
    { Baro581 b; b.regs[Bmp581::Reg::kStatus] = 0x06; CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::NotReady); }
    { Baro581 b; b.readback_mask[Bmp581::Reg::kOsrConfig] = 0; CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::ConfigCheck); }
    { Baro581 b; b.regs[Bmp581::Reg::kOsrEff] = 0; CHECK(Bmp581::init(b, &fake_delay) == Bmp581Status::OdrInvalid); }
}

TEST(drivers, bmp581_decode) {
    uint8_t raw[6];
    hal::BaroSample s;
    put24(raw, 25 * 65536 + 32768);  // 25.5 C
    put24(raw + 3, 101325 * 64 + 16);  // 101325.25 Pa
    CHECK(Bmp581::decode(raw, s));
    CHECK_NEAR(s.temp_c, 25.5f, 1e-4);
    CHECK_NEAR(s.pressure_pa, 101325.25f, 0.01);
    put24(raw, -10 * 65536);
    CHECK(Bmp581::decode(raw, s));
    CHECK_NEAR(s.temp_c, -10.0f, 1e-4);
    for (int fill : {0x00, 0xFF, 0x7F}) {  // wires off, wires off, no sample yet
        std::memset(raw, fill, sizeof raw);
        CHECK(!Bmp581::decode(raw, s));
    }
    CHECK_NEAR(s.temp_c, -10.0f, 1e-4);  // last good value kept
}

TEST(drivers, baro_height) {
    CHECK_NEAR(baro_height_m(101325.0f), 0.0f, 0.01);
    CHECK_NEAR(baro_height_m(89874.6f), 1000.0f, 1.0);  // ISA table
    // Near the ground 12.01 Pa is one metre: less pressure = higher.
    CHECK_NEAR(baro_height_m(101312.99f), 1.0f, 0.01);
    CHECK_NEAR(baro_height_m(99000.0f, 99000.0f), 0.0f, 0.001);
}
