// I2C1 master on PB8 (SCL) / PB9 (SDA): the compass bus on rev A, the Grove BMI088 on the rig.
//
// Two ways in:
//  - blocking read/write with timeouts, for init code (I2cRegBus wraps them as a drv::RegBus);
//  - start_read(): an interrupt-driven register read for the loop. done(ok) runs in the I2C
//    interrupt when the STOP has gone out. One transfer at a time.
// Never mix them: no blocking call while an async read is in flight.
#pragma once

#include <cstddef>
#include <cstdint>

#include "drv/reg_bus.hpp"

namespace board {

class I2c1 {
public:
    using DoneFn = void (*)(bool ok);

    // TIMINGR for a 120 MHz kernel clock (rcc_pclk1): 125 ns ticks, RM0433 timing examples.
    static constexpr uint32_t kFast400k = 0xE0320309u;  // SCLL 9, SCLH 3, SDADEL 2, SCLDEL 3
    static constexpr uint32_t kStd100k = 0xE0421F27u;   // SCLL 39, SCLH 31, SDADEL 2, SCLDEL 4

    void init(uint32_t timingr, uint8_t irq_priority);
    // Free a device left mid-read by a reset of this MCU (it holds SDA low): up to 9 SCL pulses,
    // then a STOP. Blocking, ~0.1 ms. init() runs it; run it again if a device stops answering.
    // Returns the clocks that were needed (0 = the bus was free).
    uint32_t unstick();

    bool read(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len);
    bool write(uint8_t addr, uint8_t reg, uint8_t value);

    bool start_read(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, DoneFn done);
    bool start_write(uint8_t addr, uint8_t reg, uint8_t value, DoneFn done);
    bool busy() const { return state_ != State::Idle; }

    // Disable and re-enable the peripheral (clears a stuck transfer). Not from an interrupt
    // that could race an in-flight transfer's interrupt.
    void recover();

    uint32_t errors() const { return errors_; }   // NACKs, bus errors, timeouts
    uint32_t recoveries() const { return recoveries_; }

    // Interrupt entry points (I2C1_EV_IRQHandler / I2C1_ER_IRQHandler call these).
    void on_event();
    void on_error();

private:
    enum class State : uint8_t { Idle, Addr, Data, Write };
    bool wait(uint32_t mask, uint32_t timeout_us, uint32_t& isr);
    bool finish_blocking(bool ok);
    void finish_async(bool ok);

    volatile State state_ = State::Idle;
    uint8_t addr_ = 0, reg_ = 0, value_ = 0;
    uint8_t* buf_ = nullptr;
    size_t len_ = 0, idx_ = 0;
    bool failed_ = false;
    DoneFn done_ = nullptr;
    uint32_t errors_ = 0, recoveries_ = 0;
    uint32_t timingr_ = kFast400k;
};

extern I2c1 g_i2c1;

// One device (7-bit address) on I2C1 as a register bus.
class I2cRegBus final : public drv::RegBus {
public:
    I2cRegBus(I2c1& bus, uint8_t addr) : bus_(bus), addr_(addr) {}
    bool read(uint8_t reg, uint8_t* buf, size_t len) override { return bus_.read(addr_, reg, buf, len); }
    bool write(uint8_t reg, uint8_t value) override { return bus_.write(addr_, reg, value); }
    uint8_t addr() const { return addr_; }

private:
    I2c1& bus_;
    uint8_t addr_;
};

}  // namespace board
