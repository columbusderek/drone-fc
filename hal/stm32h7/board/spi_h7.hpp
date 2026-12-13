// SPI4 master for the barometer: SCK PE2, CS PE4, MISO PE5, MOSI PE6 (FC_HARDWARE pin map).
// Mode 0, 8-bit, 1.875 MHz (120 MHz / 64) for the rig's flying leads.
//
// Transfers are polled but at most 8 bytes, the size of SPI4's FIFO: the whole transfer is
// queued before it starts, so a higher-priority interrupt in the middle cannot lose a byte.
// One user at a time: the caller keeps the background loop and the interrupt apart.
#pragma once

#include <cstddef>
#include <cstdint>

#include "drv/reg_bus.hpp"

namespace board {

class Spi4Bus final : public drv::RegBus {
public:
    void init();
    bool read(uint8_t reg, uint8_t* buf, size_t len) override;  // len 1..7
    bool write(uint8_t reg, uint8_t value) override;
    uint32_t errors() const { return errors_; }  // timeouts and SPI error flags

private:
    static constexpr size_t kFifo = 8;
    bool transfer(uint8_t* data, size_t n);  // data: out, then in
    uint32_t errors_ = 0;
};

}  // namespace board
