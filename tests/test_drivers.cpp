#include <cmath>
#include <cstring>
#include <initializer_list>

#include "drv/bmi088.hpp"
#include "drv/bmp581.hpp"
#include "drv/ibus.hpp"
#include "drv/ist83xx.hpp"
#include "drv/ublox.hpp"
#include "drv/usb_cdc.hpp"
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

// FC_BRINGUP.md 6.4: the board's own directions, from what the chip measures in each position.
TEST(drivers, bmi088_rev_a_axes) {
    Bmi088 imu;
    Bmi088Config cfg;
    cfg.axes = kFcRevA;
    imu.configure_scales(cfg);
    const auto raw = [](int x, int y, int z, uint8_t (&r)[6]) {
        const int v[3] = {x, y, z};
        for (int i = 0; i < 3; ++i) {
            const uint16_t u = static_cast<uint16_t>(static_cast<int16_t>(v[i]));
            r[2 * i] = static_cast<uint8_t>(u & 0xFFu);
            r[2 * i + 1] = static_cast<uint8_t>(u >> 8);
        }
    };
    uint8_t r[6];
    raw(0, 0, 1365, r);  // level: the chip's z points up
    CHECK_NEAR(imu.accel(r).z, -fc::kGravity, 0.01);
    raw(0, -1365, 0, r);  // front edge up: the chip's -y points up
    CHECK_NEAR(imu.accel(r).x, fc::kGravity, 0.01);
    raw(1365, 0, 0, r);  // right edge down: the chip's +x (board left) points up
    CHECK_NEAR(imu.accel(r).y, -fc::kGravity, 0.01);
    // A rotation, not a mirror image: forward x right = down.
    const auto col = [](int i) {
        fc::Vec3 v{0, 0, 0};
        const float s = static_cast<float>(kFcRevA.sign[i]);
        if (kFcRevA.axis[i] == 0) v.x = s;
        if (kFcRevA.axis[i] == 1) v.y = s;
        if (kFcRevA.axis[i] == 2) v.z = s;
        return v;
    };
    const fc::Vec3 f = col(0), q = col(1), d = col(2);
    CHECK_NEAR(f.y * q.z - f.z * q.y, d.x, 1e-6);
    CHECK_NEAR(f.z * q.x - f.x * q.z, d.y, 1e-6);
    CHECK_NEAR(f.x * q.y - f.y * q.x, d.z, 1e-6);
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

// --- u-blox GPS --------------------------------------------------------------------------

namespace {

void put32(uint8_t* b, uint32_t v) {
    for (int i = 0; i < 4; ++i) b[i] = static_cast<uint8_t>(v >> (8 * i));
}

void make_pvt(uint8_t p[92]) {
    std::memset(p, 0, 92);
    p[20] = 3;
    p[21] = 0x01;
    p[23] = 14;
    put32(p + 24, static_cast<uint32_t>(-1234567890));  // -123.456789 deg lon
    put32(p + 28, 456789012u);                           // 45.6789012 deg lat
    put32(p + 32, 999000u);                              // ellipsoid height: not the one used
    put32(p + 36, 123456u);                              // 123.456 m MSL
    put32(p + 40, 1500u);
    put32(p + 44, 2500u);
    put32(p + 48, 1000u);
    put32(p + 52, static_cast<uint32_t>(-2000));
    put32(p + 56, 300u);
}

// A module that only hears and speaks at its own baud rate.
struct FakeGps : GpsPort {
    Ublox* gps = nullptr;
    uint32_t module_baud, host_baud = 0, t = 0;
    bool alive = true, refuse = false, configured = false;
    uint8_t last[128] = {};
    size_t last_len = 0;
    UbxParser rx;
    explicit FakeGps(uint32_t baud) : module_baud(baud) {}
    void set_baud(uint32_t b) override { host_baud = b; }
    void send(uint8_t cls, uint8_t id, const uint8_t* p, size_t n) {
        uint8_t f[128];
        const size_t len = ubx_frame(f, sizeof f, cls, id, p, n);
        for (size_t i = 0; i < len; ++i)
            gps->feed(host_baud == module_baud ? f[i] : static_cast<uint8_t>(f[i] * 37u + 11u), t);
    }
    void write(const uint8_t* d, size_t n) override {
        std::memcpy(last, d, n);
        last_len = n;
        if (!alive || host_baud != module_baud) return;
        for (size_t i = 0; i < n; ++i) {
            if (!rx.feed(d[i]) || rx.cls() != 0x06 || rx.id() != 0x8A) continue;
            const uint8_t ack[2] = {0x06, 0x8A};
            send(0x05, refuse ? 0x00 : 0x01, ack, 2);
            if (refuse) return;
            const uint8_t* p = rx.payload();
            if (p[4] == 0x01 && p[6] == 0x52) module_baud = p[8] | (p[9] << 8) | (p[10] << 16);
            else configured = true;
        }
    }
    void run(uint32_t ms) {  // 5 fixes a second once configured
        for (uint32_t i = 0; i < ms; ++i, t += 1000) {
            gps->poll(t);
            if (alive && configured && (t / 1000) % 200 == 0) {
                uint8_t p[92];
                make_pvt(p);
                send(0x01, 0x07, p, sizeof p);
            }
        }
    }
};

}  // namespace

TEST(drivers, ubx_known_frame) {
    // UBX-CFG-RATE poll: the checksum is a published example (B5 62 06 08 00 00 0E 30).
    uint8_t f[8];
    CHECK(ubx_frame(f, sizeof f, 0x06, 0x08, nullptr, 0) == 8);
    CHECK(f[6] == 0x0E && f[7] == 0x30);
}

TEST(drivers, ubx_parser_skips_nmea_and_bad_frames) {
    uint8_t p[92], f[100];
    make_pvt(p);
    const size_t n = ubx_frame(f, sizeof f, 0x01, 0x07, p, sizeof p);
    UbxParser u;
    int good = 0;
    for (const char* c = "$GNGGA,,,,,,0,00,99.99*7B\r\n"; *c; ++c) good += u.feed(static_cast<uint8_t>(*c));
    f[30] ^= 1;
    for (size_t i = 0; i < n; ++i) good += u.feed(f[i]);
    CHECK(good == 0);
    CHECK(u.checksum_errors() == 1);
    f[30] ^= 1;
    u.feed(0xB5);  // a stray first sync byte right before the real frame
    for (size_t i = 0; i < n; ++i) good += u.feed(f[i]);
    CHECK(good == 1);
    for (int b : {0xB5, 0x62, 0x01, 0x35, 0xFF, 0xFF}) u.feed(static_cast<uint8_t>(b));  // absurd length: no hang
    for (size_t i = 0; i < n; ++i) good += u.feed(f[i]);
    CHECK(good == 2);
}

TEST(drivers, ubx_decodes_pvt) {
    uint8_t p[92];
    make_pvt(p);
    hal::GpsFix g;
    CHECK(ubx_decode_pvt(p, sizeof p, g));
    CHECK(g.fix_type == 3 && g.num_sv == 14);
    CHECK_NEAR(g.lat_deg, 45.6789012, 1e-9);
    CHECK_NEAR(g.lon_deg, -123.456789, 1e-9);
    CHECK_NEAR(g.alt_msl_m, 123.456f, 1e-3);
    CHECK_NEAR(g.h_acc_m, 1.5f, 1e-6);
    CHECK_NEAR(g.v_acc_m, 2.5f, 1e-6);
    CHECK_NEAR(g.vel_ned[0], 1.0f, 1e-6);
    CHECK_NEAR(g.vel_ned[1], -2.0f, 1e-6);
    CHECK_NEAR(g.vel_ned[2], 0.3f, 1e-6);
    p[21] = 0;  // the module does not trust this fix
    CHECK(ubx_decode_pvt(p, sizeof p, g));
    CHECK(g.fix_type == 0);
    CHECK(!ubx_decode_pvt(p, 84, g));
}

TEST(drivers, ublox_configures_at_default_baud) {
    FakeGps m(115200);
    Ublox g(m);
    m.gps = &g;
    m.run(1100);
    CHECK(g.state() == Ublox::State::Running);
    CHECK(g.found_baud() == 115200);
    CHECK(g.fixes() >= 5);
    CHECK(g.fix().num_sv == 14);
    CHECK(m.last_len == 8 + 4 + 5 + 5 + 5 + 6 + 5);
}

TEST(drivers, ublox_finds_other_bauds_and_moves_them) {
    for (uint32_t baud : {38400u, 230400u, 9600u}) {
        FakeGps m(baud);
        Ublox g(m);
        m.gps = &g;
        m.run(4000);
        CHECK(g.state() == Ublox::State::Running);
        CHECK(m.module_baud == 115200 && m.host_baud == 115200);
        CHECK(g.fixes() > 0);
    }
}

TEST(drivers, ublox_recovers_after_power_loss) {
    FakeGps m(115200);
    Ublox g(m);
    m.gps = &g;
    m.run(1000);
    m.alive = false;
    m.run(5000);
    CHECK(g.state() == Ublox::State::Searching);
    CHECK(g.restarts() == 1);
    const uint32_t before = g.fixes();
    m.alive = true;
    m.configured = false;  // its RAM settings are gone
    m.run(5000);
    CHECK(g.state() == Ublox::State::Running);
    CHECK(g.fixes() > before);
}

TEST(drivers, ublox_counts_refused_config) {
    FakeGps m(115200);
    m.refuse = true;
    Ublox g(m);
    m.gps = &g;
    m.run(1000);
    CHECK(g.state() == Ublox::State::Searching);
    CHECK(g.refused() >= 1);
}

// --- IST8308 / IST8310 -------------------------------------------------------------------

namespace {
struct FakeMag : FakeBus {
    uint8_t reset_reg;
    FakeMag(uint8_t id, uint8_t rst) : reset_reg(rst) { regs[0] = id; readback_mask[rst] = 0; }  // reset bit self-clears
};
}  // namespace

TEST(drivers, ist83xx_identify_and_init) {
    FakeMag a(0x08, 0x32);
    a.regs[0x31] = 0x09;  // bits that must be cleared
    Ist83xx m;
    CHECK(Ist83xx::identify(a) == Ist83xx::Model::Ist8308);
    CHECK(m.init(a, Ist83xx::Model::Ist8308, &fake_delay) == Ist83xx::Status::Ok);
    CHECK(a.find_write(0x32) == 0);
    CHECK(a.regs[0x31] == 0x06);
    CHECK(a.regs[0x34] == 0x01);
    CHECK(a.regs[0x41] == 0x2D);
    CHECK(!m.needs_trigger() && m.data_reg() == 0x10);

    FakeMag b(0x10, 0x0B);
    CHECK(Ist83xx::identify(b) == Ist83xx::Model::Ist8310);
    CHECK(m.init(b, Ist83xx::Model::Ist8310, &fake_delay) == Ist83xx::Status::Ok);
    CHECK(b.regs[0x0D] == 0x70);
    CHECK(b.regs[0x41] == 0x24);
    CHECK(b.regs[0x42] == 0xC0);
    CHECK(m.needs_trigger() && m.data_reg() == 0x02);
}

TEST(drivers, ist83xx_faults) {
    Ist83xx m;
    { FakeMag a(0x08, 0x32); a.dead = true; CHECK(Ist83xx::identify(a) == Ist83xx::Model::None); }
    { FakeMag a(0x55, 0x32); CHECK(Ist83xx::identify(a) == Ist83xx::Model::None); }
    { FakeMag a(0x08, 0x32); a.readback_mask[0x32] = 0xFF;  // reset never finishes
      CHECK(m.init(a, Ist83xx::Model::Ist8308, &fake_delay) == Ist83xx::Status::NotReady); }
    { FakeMag a(0x08, 0x32); a.readback_mask[0x41] = 0;
      CHECK(m.init(a, Ist83xx::Model::Ist8308, &fake_delay) == Ist83xx::Status::ConfigCheck); }
    CHECK(m.model() == Ist83xx::Model::None);
}

TEST(drivers, ist83xx_decode) {
    Ist83xx m;
    fc::Vec3 g{9, 9, 9};
    // Chip x = +660 (0.5 G), y = -264 (-0.2 G), z = +528 (0.4 G).
    uint8_t raw[7] = {0x00, 0x94, 0x02, 0xF8, 0xFE, 0x10, 0x02};
    CHECK(!m.decode(raw, g));  // no new sample
    CHECK_NEAR(g.x, 9.0f, 0);
    raw[0] = 0x01;
    CHECK(m.decode(raw, g));
    CHECK_NEAR(g.x, -0.2f, 1e-5);  // forward = chip y
    CHECK_NEAR(g.y, 0.5f, 1e-5);   // right = chip x
    CHECK_NEAR(g.z, 0.4f, 1e-5);   // down = chip z
}

// Bench readings from the real Micro M10 (IST8308), uncalibrated: the mapping must put each
// direction in the right quadrant.
TEST(drivers, ist83xx_axes_on_micro_m10) {
    struct Pose { float chip_ut[3]; float heading_deg; };
    const Pose poses[] = {
        {{-7.4f, 31.1f, 39.6f}, 0.0f},
        {{-22.3f, 8.5f, 46.3f}, 90.0f},
        {{-11.1f, -18.7f, 56.5f}, 180.0f},
        {{28.8f, 3.0f, 41.8f}, 270.0f},
    };
    Ist83xx m;
    for (const Pose& p : poses) {
        uint8_t raw[7] = {0x01};
        for (int i = 0; i < 3; ++i) {
            const int16_t v = static_cast<int16_t>(p.chip_ut[i] * 13.2f);
            raw[1 + 2 * i] = static_cast<uint8_t>(v & 0xFF);
            raw[2 + 2 * i] = static_cast<uint8_t>((v >> 8) & 0xFF);
        }
        fc::Vec3 g{};
        CHECK(m.decode(raw, g));
        CHECK(g.z > 0.3f);  // the field points down in the northern hemisphere
        float err = std::atan2(-g.y, g.x) * 57.29578f - p.heading_deg;
        while (err < -180.0f) err += 360.0f;
        while (err > 180.0f) err -= 360.0f;
        CHECK(std::fabs(err) < 45.0f);
    }
}

// --- USB serial port ------------------------------------------------------------------------

using CdcKind = UsbCdc::Reply::Kind;

static UsbCdc::Reply cdc_ask(UsbCdc& u, uint8_t type, uint8_t req, uint16_t value, uint16_t index, uint16_t len) {
    const uint8_t s[8] = {type, req, static_cast<uint8_t>(value & 0xFF), static_cast<uint8_t>(value >> 8),
                          static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>(index >> 8),
                          static_cast<uint8_t>(len & 0xFF), static_cast<uint8_t>(len >> 8)};
    return u.setup(s);
}

TEST(drivers, usb_cdc_descriptors) {
    UsbCdc u;
    UsbCdc::Reply r = cdc_ask(u, 0x80, 6, 0x0100, 0, 64);
    CHECK(r.kind == CdcKind::Send && r.len == 18 && r.data[0] == 18 && r.data[1] == 1);
    CHECK(r.data[7] == 64);
    CHECK(cdc_ask(u, 0x80, 6, 0x0100, 0, 8).len == 8);  // the host's first, short question
    CHECK(cdc_ask(u, 0x80, 6, 0x0200, 0, 9).len == 9);
    r = cdc_ask(u, 0x80, 6, 0x0200, 0, 255);
    CHECK(r.len == (r.data[2] | (r.data[3] << 8)));
    // Every block's length leads exactly to the end, with the promised interfaces and endpoints.
    int at = 0, interfaces = 0, endpoints = 0, promised = 0;
    while (at < r.len && r.data[at] != 0) {
        if (r.data[at + 1] == 4) {
            ++interfaces;
            promised += r.data[at + 4];
        }
        if (r.data[at + 1] == 5) ++endpoints;
        at += r.data[at];
    }
    CHECK(at == r.len);
    CHECK(interfaces == r.data[4] && endpoints == promised && endpoints == 3);
    CHECK(cdc_ask(u, 0x80, 6, 0x0600, 0, 10).kind == CdcKind::Stall);  // high-speed question
    CHECK(cdc_ask(u, 0x80, 6, 0x0309, 0, 255).kind == CdcKind::Stall);
}

TEST(drivers, usb_cdc_serial_number) {
    UsbCdc u;
    const uint32_t uid[3] = {0x00270033, 0x3132510B, 0x0000ABCD};
    u.set_serial(uid);
    const UsbCdc::Reply r = cdc_ask(u, 0x80, 6, 0x0303, 0x0409, 255);
    CHECK(r.len == 50 && r.data[0] == 50 && r.data[1] == 3);
    const char* want = "002700333132510B0000ABCD";
    for (int i = 0; i < 24; ++i) CHECK(r.data[2 + 2 * i] == want[i] && r.data[3 + 2 * i] == 0);
}

TEST(drivers, usb_cdc_enumerates_and_opens) {
    UsbCdc u;
    CHECK(cdc_ask(u, 0x00, 5, 17, 0, 0).kind == CdcKind::Ack);
    CHECK(u.address() == 17 && !u.configured());
    CHECK(cdc_ask(u, 0x21, 0x22, 1, 0, 0).kind == CdcKind::Ack);
    CHECK(!u.port_open());  // not before it is configured
    CHECK(cdc_ask(u, 0x00, 9, 1, 0, 0).kind == CdcKind::Ack);
    CHECK(u.configured() && !u.port_open());
    CHECK(cdc_ask(u, 0x80, 8, 0, 0, 1).data[0] == 1);
    CHECK(cdc_ask(u, 0x21, 0x22, 3, 0, 0).kind == CdcKind::Ack);
    CHECK(u.port_open());
    CHECK(cdc_ask(u, 0x21, 0x22, 0, 0, 0).kind == CdcKind::Ack);
    CHECK(!u.port_open());
    CHECK(cdc_ask(u, 0x00, 9, 2, 0, 0).kind == CdcKind::Stall);
    u.reset();
    CHECK(u.address() == 0 && !u.configured());
}

TEST(drivers, usb_cdc_line_coding_and_halt) {
    UsbCdc u;
    CHECK(u.baud() == 115200);
    const UsbCdc::Reply r = cdc_ask(u, 0x21, 0x20, 0, 0, 7);
    CHECK(r.kind == CdcKind::Receive && r.len == 7);
    const uint8_t line[7] = {0x00, 0x10, 0x0E, 0x00, 0, 0, 8};  // 921600
    u.data_out(line, 7);
    CHECK(u.baud() == 921600);
    u.data_out(line, 3);  // short: ignored
    CHECK(cdc_ask(u, 0xA1, 0x21, 0, 0, 7).data[2] == 0x0E);
    CHECK(cdc_ask(u, 0x21, 0x20, 0, 0, 200).kind == CdcKind::Stall);
    CHECK(cdc_ask(u, 0x02, 1, 0, 0x81, 0).kind == CdcKind::Ack);
    CHECK(u.take_cleared_halt() == 0x81 && u.take_cleared_halt() == 0);
    CHECK(cdc_ask(u, 0x40, 1, 0, 0, 0).kind == CdcKind::Stall);  // vendor request
}
