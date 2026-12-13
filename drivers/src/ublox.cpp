#include "drv/ublox.hpp"

namespace drv {

namespace {

constexpr uint8_t kSync1 = 0xB5, kSync2 = 0x62;
constexpr uint8_t kClsNav = 0x01, kIdPvt = 0x07;
constexpr uint8_t kClsAck = 0x05, kIdNak = 0x00, kIdAck = 0x01;
constexpr uint8_t kClsCfg = 0x06, kIdValset = 0x8A;
constexpr uint32_t kBauds[] = {115200, 38400, 230400, 9600, 57600, 460800};

uint32_t u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
int32_t i32(const uint8_t* p) { return static_cast<int32_t>(u32(p)); }
float mm(int32_t v) { return static_cast<float>(v) * 0.001f; }

struct Setting {
    uint32_t key;
    uint32_t value;
};
// The value's size is in the key: bits 30..28 = 1 (bit) or 2 (1 byte), 3 (2 bytes), 4 (4 bytes).
size_t value_size(uint32_t key) {
    const uint32_t s = (key >> 28) & 7u;
    return s <= 2u ? 1u : (s == 3u ? 2u : 4u);
}

size_t valset(uint8_t* out, size_t cap, const Setting* s, size_t n) {
    uint8_t p[UbxParser::kMaxPayload] = {0x00, 0x01, 0x00, 0x00};  // version 0, RAM layer
    size_t len = 4;
    for (size_t i = 0; i < n; ++i) {
        const size_t vs = value_size(s[i].key);
        if (len + 4 + vs > sizeof p) return 0;
        for (size_t k = 0; k < 4; ++k) p[len++] = static_cast<uint8_t>(s[i].key >> (8 * k));
        for (size_t k = 0; k < vs; ++k) p[len++] = static_cast<uint8_t>(s[i].value >> (8 * k));
    }
    return ubx_frame(out, cap, kClsCfg, kIdValset, p, len);
}

}  // namespace

bool UbxParser::feed(uint8_t b) {
    const auto sum = [this](uint8_t v) {
        a_ = static_cast<uint8_t>(a_ + v);
        b_ = static_cast<uint8_t>(b_ + a_);
    };
    switch (st_) {
        case St::Sync1:
            if (b == kSync1) st_ = St::Sync2;
            break;
        case St::Sync2:
            a_ = b_ = 0;
            st_ = b == kSync2 ? St::Cls : (b == kSync1 ? St::Sync2 : St::Sync1);
            break;
        case St::Cls: cls_ = b; sum(b); st_ = St::Id; break;
        case St::Id: id_ = b; sum(b); st_ = St::Len1; break;
        case St::Len1: len_ = b; sum(b); st_ = St::Len2; break;
        case St::Len2:
            len_ = static_cast<uint16_t>(len_ | (b << 8));
            sum(b);
            idx_ = 0;
            // Too long: not for us (or a false start in noise). Look for the next sync at once.
            st_ = len_ > kMaxPayload ? St::Sync1 : (len_ ? St::Payload : St::CkA);
            break;
        case St::Payload:
            buf_[idx_++] = b;
            sum(b);
            if (idx_ == len_) st_ = St::CkA;
            break;
        case St::CkA: ck_a_ = b; st_ = St::CkB; break;
        case St::CkB:
            st_ = St::Sync1;
            if (ck_a_ == a_ && b == b_) return true;
            ++bad_;
            break;
    }
    return false;
}

size_t ubx_frame(uint8_t* out, size_t cap, uint8_t cls, uint8_t id, const uint8_t* payload, size_t len) {
    if (len + 8 > cap) return 0;
    out[0] = kSync1;
    out[1] = kSync2;
    out[2] = cls;
    out[3] = id;
    out[4] = static_cast<uint8_t>(len & 0xFFu);
    out[5] = static_cast<uint8_t>(len >> 8);
    for (size_t i = 0; i < len; ++i) out[6 + i] = payload[i];
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6 + len; ++i) {
        a = static_cast<uint8_t>(a + out[i]);
        b = static_cast<uint8_t>(b + a);
    }
    out[6 + len] = a;
    out[7 + len] = b;
    return len + 8;
}

bool ubx_decode_pvt(const uint8_t* p, size_t len, hal::GpsFix& out) {
    if (len != 92) return false;
    out.fix_type = (p[21] & 0x01u) ? p[20] : 0u;  // gnssFixOK
    out.num_sv = p[23];
    out.lon_deg = static_cast<double>(i32(p + 24)) * 1e-7;
    out.lat_deg = static_cast<double>(i32(p + 28)) * 1e-7;
    out.alt_msl_m = mm(i32(p + 36));
    out.h_acc_m = static_cast<float>(u32(p + 40)) * 0.001f;
    out.v_acc_m = static_cast<float>(u32(p + 44)) * 0.001f;
    for (int i = 0; i < 3; ++i) out.vel_ned[i] = mm(i32(p + 48 + 4 * i));
    return true;
}

void Ublox::feed(uint8_t byte, uint32_t t_us) {
    if (!parser_.feed(byte)) return;
    const uint8_t* p = parser_.payload();
    if (parser_.cls() == kClsNav && parser_.id() == kIdPvt) {
        if (!ubx_decode_pvt(p, parser_.len(), fix_)) return;
        fix_.t_us = t_us;
        last_fix_us_ = t_us;
        fixes_ = fixes_ + 1u;
    } else if (parser_.cls() == kClsAck && parser_.len() == 2 && p[0] == kClsCfg && p[1] == kIdValset) {
        if (parser_.id() == kIdAck) ack_ = true;
        else if (parser_.id() == kIdNak) naks_ = naks_ + 1u;
    }
}

void Ublox::send_config(uint32_t now_us) {
    static constexpr Setting kConfig[] = {
        {0x10740001, 1},    // UART1 output: UBX on
        {0x10740002, 0},    //               NMEA off
        {0x20910007, 1},    // NAV-PVT on UART1, every solution
        {0x30210001, 200},  // a solution every 200 ms
        {0x20110021, 7},    // dynamic model: airborne, < 2 g
    };
    uint8_t f[UbxParser::kMaxPayload + 8];
    ack_ = false;
    sent_us_ = now_us;
    port_.write(f, valset(f, sizeof f, kConfig, sizeof kConfig / sizeof kConfig[0]));
}

void Ublox::try_baud(uint32_t now_us) {
    port_.set_baud(kBauds[baud_idx_]);
    send_config(now_us);
}

void Ublox::poll(uint32_t now_us) {
    if (!started_) {
        started_ = true;
        try_baud(now_us);
        return;
    }
    if (state_ == State::Running) {
        // Signed: a fix may arrive (interrupt) after now_us was read.
        if (static_cast<int32_t>(now_us - last_fix_us_) > static_cast<int32_t>(kFixTimeoutUs)) {
            state_ = State::Searching;
            ++restarts_;
            baud_idx_ = 0;
            try_baud(now_us);
        }
        return;
    }
    if (ack_) {
        found_baud_ = kBauds[baud_idx_];
        if (found_baud_ != kBaud) {  // move it to ours; the next poll rounds confirm there
            const Setting s{0x40520001, kBaud};
            uint8_t f[32];
            port_.write(f, valset(f, sizeof f, &s, 1));
            baud_idx_ = 0;
            try_baud(now_us);
            return;
        }
        last_fix_us_ = now_us;
        state_ = State::Running;
        return;
    }
    if (now_us - sent_us_ > kAckTimeoutUs) {
        baud_idx_ = static_cast<uint8_t>((baud_idx_ + 1u) % (sizeof kBauds / sizeof kBauds[0]));
        try_baud(now_us);
    }
}

}  // namespace drv
