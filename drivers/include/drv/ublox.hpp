// u-blox M10 GPS over a UART, UBX protocol.
//
//   UbxParser: bytes in, checked messages out (anything that is not UBX, e.g. NMEA, is skipped).
//   Ublox:     finds the module's baud rate, configures it (UBX-CFG-VALSET: NAV-PVT only, no
//              NMEA, 5 Hz, airborne model) and decodes the fixes. If the fixes stop (module
//              unplugged or restarted: the settings are kept in its RAM only) it starts over.
//
// Message and key numbers: u-blox M10 interface description, checked against PX4's ubx.h.
// feed() may run in the UART interrupt and poll() in the background loop.
#pragma once

#include <cstddef>
#include <cstdint>

#include "hal/hal.hpp"

namespace drv {

class UbxParser {
public:
    static constexpr size_t kMaxPayload = 100;  // NAV-PVT is 92; longer messages are skipped

    // True when this byte completed a message with a good checksum.
    bool feed(uint8_t b);
    uint8_t cls() const { return cls_; }
    uint8_t id() const { return id_; }
    size_t len() const { return len_; }
    const uint8_t* payload() const { return buf_; }
    uint32_t checksum_errors() const { return bad_; }

private:
    enum class St : uint8_t { Sync1, Sync2, Cls, Id, Len1, Len2, Payload, CkA, CkB };
    St st_ = St::Sync1;
    uint8_t cls_ = 0, id_ = 0, a_ = 0, b_ = 0, ck_a_ = 0;
    uint16_t len_ = 0, idx_ = 0;
    uint8_t buf_[kMaxPayload] = {};
    uint32_t bad_ = 0;
};

// Builds one UBX message. 0 if it does not fit.
size_t ubx_frame(uint8_t* out, size_t cap, uint8_t cls, uint8_t id, const uint8_t* payload, size_t len);

// NAV-PVT payload -> fix (t_us is left alone). fix_type is 0 unless the module itself marks the
// fix as good. False if the length is wrong.
bool ubx_decode_pvt(const uint8_t* payload, size_t len, hal::GpsFix& out);

class GpsPort {
public:
    virtual ~GpsPort() = default;
    virtual void set_baud(uint32_t baud) = 0;
    virtual void write(const uint8_t* data, size_t len) = 0;
};

class Ublox {
public:
    enum class State : uint8_t { Searching, Running };
    static constexpr uint32_t kBaud = 115200;         // the Holybro module's default; kept
    static constexpr uint32_t kAckTimeoutUs = 400000;
    static constexpr uint32_t kFixTimeoutUs = 3000000;

    explicit Ublox(GpsPort& port) : port_(port) {}

    void poll(uint32_t now_us);             // background, often
    void feed(uint8_t byte, uint32_t t_us);  // every received byte

    State state() const { return state_; }
    uint32_t found_baud() const { return found_baud_; }  // where it answered (0 = not yet)
    uint32_t fixes() const { return fixes_; }            // NAV-PVT messages, with or without a fix
    uint32_t refused() const { return naks_; }           // settings the module rejected
    uint32_t restarts() const { return restarts_; }
    uint32_t checksum_errors() const { return parser_.checksum_errors(); }
    const hal::GpsFix& fix() const { return fix_; }      // read with the UART interrupt off

private:
    void try_baud(uint32_t now_us);
    void send_config(uint32_t now_us);

    GpsPort& port_;
    UbxParser parser_;
    State state_ = State::Searching;
    bool started_ = false;
    uint8_t baud_idx_ = 0;
    uint32_t found_baud_ = 0;
    uint32_t sent_us_ = 0;
    uint32_t restarts_ = 0;
    // Written by feed():
    volatile bool ack_ = false;
    volatile uint32_t naks_ = 0, fixes_ = 0, last_fix_us_ = 0;
    hal::GpsFix fix_;
};

}  // namespace drv
