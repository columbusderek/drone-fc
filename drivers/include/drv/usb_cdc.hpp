// USB serial port (CDC-ACM), the part without hardware: descriptors and control requests.
// The board code owns the USB peripheral, passes every SETUP packet to setup() and does what the
// reply says. Kept apart so the PC tests can run it.
//
// Vendor/product 1209:0001 is the pid.codes number for private testing: not for a product.
#pragma once

#include <cstddef>
#include <cstdint>

namespace drv {

class UsbCdc {
public:
    static constexpr uint8_t kEpData = 1;    // bulk, IN and OUT
    static constexpr uint8_t kEpNotify = 2;  // interrupt IN: required by the class, never used
    static constexpr uint16_t kPacket = 64;
    static constexpr uint16_t kNotifyPacket = 8;

    struct Reply {
        enum class Kind : uint8_t {
            Stall,    // not supported
            Ack,      // no data: send the zero-length status packet
            Send,     // send data[0..len), then expect the status packet
            Receive,  // expect len bytes, give them to data_out(), then send the status packet
        };
        Kind kind = Kind::Stall;
        const uint8_t* data = nullptr;
        uint16_t len = 0;
        // True when fewer bytes than asked for are sent and the last packet is full: the host then
        // needs a zero-length packet to know it is over.
        bool zlp = false;
    };

    void set_serial(const uint32_t uid[3]);  // call before the first setup()
    void reset();                            // USB bus reset or cable out

    Reply setup(const uint8_t s[8]);
    void data_out(const uint8_t* d, size_t n);

    uint8_t address() const { return address_; }
    bool configured() const { return configured_; }
    bool port_open() const { return configured_ && dtr_; }  // a program on the PC has the port open
    uint32_t baud() const;                                  // what the PC asked for; has no effect
    // Endpoint whose halt the host just cleared (0 = none): its data toggle restarts at DATA0.
    uint8_t take_cleared_halt();

private:
    Reply send(const uint8_t* d, size_t n, uint16_t asked) const;
    Reply string(uint8_t index, uint16_t asked);

    uint8_t address_ = 0;
    uint8_t cleared_ = 0;
    bool configured_ = false, dtr_ = false;
    uint8_t line_[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8};  // 115200 8N1
    char serial_[25] = "0";
    uint8_t buf_[64] = {};
};

}  // namespace drv
