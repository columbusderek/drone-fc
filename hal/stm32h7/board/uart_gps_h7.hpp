// UART4 for the GPS: RX PD0 (interrupt, FIFO on), TX PD1 (polled, background only).
#pragma once

#include <cstddef>
#include <cstdint>

#include "drv/ublox.hpp"

namespace board {

class GpsUart final : public drv::GpsPort {
public:
    void init(uint32_t kernel_hz, uint8_t irq_priority);  // interrupt stays off until set_baud()
    void set_baud(uint32_t baud) override;                // waits for pending output first
    void write(const uint8_t* data, size_t len) override;

private:
    uint32_t kernel_hz_ = 0;
};

}  // namespace board
