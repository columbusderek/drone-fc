// SPI1 master for the rev A board's BMI088: SCK PA5, MISO PA6, MOSI PD7, accel CS PB12, gyro CS
// PD11 (FC_HARDWARE pin map). Mode 0, 8-bit, 7.5 MHz (PLL1Q 120 MHz / 16; the chip allows 10).
//
// Transfers are polled and short (at most 8 bytes, SPI1's FIFO holds 16), so the 2 kHz interrupt
// can do them directly: a gyro read takes about 8 us, an accel read about 9 us. One user at a
// time: the background loop for init, then only the IMU interrupt.
#pragma once

#include <cstddef>
#include <cstdint>

#include "drv/reg_bus.hpp"
#include "stm32h7xx.h"

namespace board {

void spi1_init();  // pins, both chip selects high, SPI1 set up
uint32_t spi1_errors();

// One chip select on SPI1 as a register bus. The BMI088's accel answers every read with one dummy
// byte first; its gyro does not.
class Spi1Device final : public drv::RegBus {
public:
    Spi1Device(uint32_t cs_port_base, uint32_t cs_pin, bool dummy_byte)
        : port_(cs_port_base), cs_(1u << cs_pin), skip_(dummy_byte ? 2u : 1u) {}
    bool read(uint8_t reg, uint8_t* buf, size_t len) override;  // len 1..6
    bool write(uint8_t reg, uint8_t value) override;

private:
    bool transfer(uint8_t* data, size_t n);
    GPIO_TypeDef* port() const { return reinterpret_cast<GPIO_TypeDef*>(port_); }
    uint32_t port_, cs_;
    size_t skip_;
};

}  // namespace board
