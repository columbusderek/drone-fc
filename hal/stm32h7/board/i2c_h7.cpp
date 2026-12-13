#include "i2c_h7.hpp"

#include "board_h7.hpp"
#include "stm32h7xx.h"

namespace board {

I2c1 g_i2c1;

namespace {
constexpr uint32_t kIrqEnables = I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_TCIE | I2C_CR1_STOPIE |
                                 I2C_CR1_NACKIE | I2C_CR1_ERRIE;
constexpr uint32_t kClearAll = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
                               I2C_ICR_ARLOCF | I2C_ICR_OVRCF | I2C_ICR_ADDRCF;
constexpr uint32_t kTimeoutUs = 2000;

uint32_t sadd(uint8_t addr) { return static_cast<uint32_t>(addr) << 1; }
uint32_t nbytes(size_t n) { return static_cast<uint32_t>(n) << I2C_CR2_NBYTES_Pos; }
}  // namespace

uint32_t I2c1::unstick() {
    constexpr uint32_t kScl = 1u << 8, kSda = 1u << 9;
    I2C1->CR1 &= ~I2C_CR1_PE;
    // Set the open-drain type and release both lines before the pins become outputs.
    GPIOB->OTYPER |= kScl | kSda;
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3u << 16) | (3u << 18))) | (1u << 16) | (1u << 18);
    GPIOB->BSRR = kScl | kSda;
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 16) | (3u << 18))) | (1u << 16) | (1u << 18);
    delay_us(10);
    uint32_t clocks = 0;
    while (!(GPIOB->IDR & kSda) && clocks < 9u) {
        GPIOB->BSRR = kScl << 16;
        delay_us(5);
        GPIOB->BSRR = kScl;
        delay_us(5);
        ++clocks;
    }
    // STOP: SDA rises while SCL is high.
    GPIOB->BSRR = kScl << 16;
    delay_us(5);
    GPIOB->BSRR = kSda << 16;
    delay_us(5);
    GPIOB->BSRR = kScl;
    delay_us(5);
    GPIOB->BSRR = kSda;
    delay_us(10);
    pin_af(GPIOB, 8u, 4u, true, Pull::Up);  // I2C1_SCL
    pin_af(GPIOB, 9u, 4u, true, Pull::Up);  // I2C1_SDA
    GPIOB->OSPEEDR &= ~((3u << 16) | (3u << 18));  // slowest edges: less crosstalk onto INT3
    recover();
    return clocks;
}

void I2c1::init(uint32_t timingr, uint8_t irq_priority) {
    timingr_ = timingr;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    RCC->APB1LENR |= RCC_APB1LENR_I2C1EN;
    (void)RCC->APB1LENR;
    // Open drain; the internal ~40 k pull-ups only back up the board's own pull-ups.
    pin_af(GPIOB, 8u, 4u, true, Pull::Up);  // I2C1_SCL
    pin_af(GPIOB, 9u, 4u, true, Pull::Up);  // I2C1_SDA
    GPIOB->OSPEEDR &= ~((3u << 16) | (3u << 18));  // slowest edges: less crosstalk onto INT3
    I2C1->CR1 = 0u;
    I2C1->TIMINGR = timingr;
    I2C1->CR1 = I2C_CR1_PE;
    (void)unstick();  // a reset can land mid-read
    NVIC_SetPriority(I2C1_EV_IRQn, irq_priority);
    NVIC_SetPriority(I2C1_ER_IRQn, irq_priority);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
}

void I2c1::recover() {
    ++recoveries_;
    I2C1->CR1 &= ~I2C_CR1_PE;
    for (int i = 0; i < 3; ++i) (void)I2C1->CR1;  // PE must stay low for 3 APB cycles
    I2C1->ICR = kClearAll;
    I2C1->TIMINGR = timingr_;
    I2C1->CR1 = I2C_CR1_PE;
    state_ = State::Idle;
}

// --- blocking ------------------------------------------------------------------------------

bool I2c1::wait(uint32_t mask, uint32_t timeout_us, uint32_t& isr) {
    const uint32_t t0 = tim5_now_us();
    for (;;) {
        isr = I2C1->ISR;
        if (isr & (mask | I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) return (isr & mask) != 0;
        if (tim5_now_us() - t0 > timeout_us) return false;
    }
}

bool I2c1::finish_blocking(bool ok) {
    if (ok) return true;
    ++errors_;
    // After a NACK the peripheral sends STOP by itself; wait for it, then start clean.
    uint32_t isr = 0;
    (void)wait(I2C_ISR_STOPF, kTimeoutUs, isr);
    recover();
    return false;
}

bool I2c1::read(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len) {
    if (busy() || len == 0 || len > 255) return false;
    uint32_t isr = 0;
    I2C1->ICR = kClearAll;
    I2C1->CR2 = sadd(addr) | nbytes(1) | I2C_CR2_START;
    if (!wait(I2C_ISR_TXIS, kTimeoutUs, isr)) return finish_blocking(false);
    I2C1->TXDR = reg;
    if (!wait(I2C_ISR_TC, kTimeoutUs, isr)) return finish_blocking(false);
    I2C1->CR2 = sadd(addr) | nbytes(len) | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND | I2C_CR2_START;
    for (size_t i = 0; i < len; ++i) {
        if (!wait(I2C_ISR_RXNE, kTimeoutUs, isr)) return finish_blocking(false);
        buf[i] = static_cast<uint8_t>(I2C1->RXDR);
    }
    if (!wait(I2C_ISR_STOPF, kTimeoutUs, isr)) return finish_blocking(false);
    I2C1->ICR = I2C_ICR_STOPCF;
    return true;
}

bool I2c1::write(uint8_t addr, uint8_t reg, uint8_t value) {
    if (busy()) return false;
    uint32_t isr = 0;
    I2C1->ICR = kClearAll;
    I2C1->CR2 = sadd(addr) | nbytes(2) | I2C_CR2_AUTOEND | I2C_CR2_START;
    if (!wait(I2C_ISR_TXIS, kTimeoutUs, isr)) return finish_blocking(false);
    I2C1->TXDR = reg;
    if (!wait(I2C_ISR_TXIS, kTimeoutUs, isr)) return finish_blocking(false);
    I2C1->TXDR = value;
    if (!wait(I2C_ISR_STOPF, kTimeoutUs, isr)) return finish_blocking(false);
    I2C1->ICR = I2C_ICR_STOPCF;
    return true;
}

// --- interrupt-driven ----------------------------------------------------------------------

bool I2c1::start_read(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, DoneFn done) {
    if (busy() || len == 0 || len > 255) return false;
    addr_ = addr;
    reg_ = reg;
    buf_ = buf;
    len_ = len;
    idx_ = 0;
    failed_ = false;
    done_ = done;
    state_ = State::Addr;
    I2C1->ICR = kClearAll;
    I2C1->CR1 |= kIrqEnables;
    I2C1->CR2 = sadd(addr) | nbytes(1) | I2C_CR2_START;
    return true;
}

bool I2c1::start_write(uint8_t addr, uint8_t reg, uint8_t value, DoneFn done) {
    if (busy()) return false;
    addr_ = addr;
    reg_ = reg;
    value_ = value;
    len_ = 2;
    idx_ = 0;
    failed_ = false;
    done_ = done;
    state_ = State::Write;
    I2C1->ICR = kClearAll;
    I2C1->CR1 |= kIrqEnables;
    I2C1->CR2 = sadd(addr) | nbytes(2) | I2C_CR2_AUTOEND | I2C_CR2_START;
    return true;
}

void I2c1::finish_async(bool ok) {
    I2C1->CR1 &= ~kIrqEnables;
    state_ = State::Idle;
    if (!ok) ++errors_;
    if (done_) done_(ok);
}

void I2c1::on_event() {
    const uint32_t isr = I2C1->ISR;
    if (state_ == State::Idle) {  // stray: nothing in flight
        I2C1->CR1 &= ~kIrqEnables;
        I2C1->ICR = kClearAll;
        return;
    }
    if (isr & I2C_ISR_NACKF) {  // STOP follows automatically
        I2C1->ICR = I2C_ICR_NACKCF;
        failed_ = true;
    }
    if (isr & I2C_ISR_TXIS) {
        if (state_ == State::Write) I2C1->TXDR = idx_++ == 0 ? reg_ : value_;
        else I2C1->TXDR = reg_;
    }
    if ((isr & I2C_ISR_TC) && state_ == State::Addr) {
        state_ = State::Data;
        I2C1->CR2 = sadd(addr_) | nbytes(len_) | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND | I2C_CR2_START;
    }
    if (isr & I2C_ISR_RXNE) {
        const uint8_t b = static_cast<uint8_t>(I2C1->RXDR);
        if (idx_ < len_) buf_[idx_++] = b;
    }
    if (isr & I2C_ISR_STOPF) {
        I2C1->ICR = I2C_ICR_STOPCF;
        finish_async(!failed_ && idx_ == len_);
    }
}

void I2c1::on_error() {
    I2C1->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    if (state_ == State::Idle) return;
    I2C1->CR1 &= ~kIrqEnables;
    recover();
    ++errors_;
    if (done_) done_(false);
}

}  // namespace board

extern "C" void I2C1_EV_IRQHandler() { board::g_i2c1.on_event(); }
extern "C" void I2C1_ER_IRQHandler() { board::g_i2c1.on_error(); }
