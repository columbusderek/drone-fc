#include "spi1_h7.hpp"

#include "board_h7.hpp"

namespace board {
namespace {
constexpr size_t kMax = 8;
volatile uint32_t g_errors = 0;

void cs_output(GPIO_TypeDef* port, uint32_t pin) {
    port->BSRR = 1u << pin;  // high before the pin becomes an output
    port->MODER = (port->MODER & ~(3u << (2u * pin))) | (1u << (2u * pin));
}
}  // namespace

uint32_t spi1_errors() { return g_errors; }

void spi1_init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIODEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;
    cs_output(GPIOB, 12u);
    cs_output(GPIOD, 11u);
    pin_af(GPIOA, 5u, 5u);
    pin_af(GPIOA, 6u, 5u, false, Pull::Down);  // no sensor: reads 0x00
    pin_af(GPIOD, 7u, 5u);
    // Kernel clock pll1_q (SPI123SEL reset value), 120 MHz.
    SPI1->CR1 = SPI_CR1_SSI;  // before MASTER, or the SPI sees another master (mode fault)
    SPI1->CFG1 = (3u << SPI_CFG1_MBR_Pos) | (7u << SPI_CFG1_DSIZE_Pos);  // /16, 8 bits
    SPI1->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_AFCNTR;       // mode 0, pins held idle
}

bool Spi1Device::transfer(uint8_t* data, size_t n) {
    SPI1->IFCR = 0xFF8u;  // clear every flag
    SPI1->CR2 = static_cast<uint32_t>(n);
    port()->BSRR = cs_ << 16;
    SPI1->CR1 |= SPI_CR1_SPE;
    for (size_t i = 0; i < n; ++i) *reinterpret_cast<volatile uint8_t*>(&SPI1->TXDR) = data[i];
    SPI1->CR1 |= SPI_CR1_CSTART;
    const uint32_t t0 = tim5_now_us();
    bool ok = true;
    while (!(SPI1->SR & SPI_SR_EOT)) {
        if (tim5_now_us() - t0 > 100u) {  // 8 bytes take 9 us
            ok = false;
            break;
        }
    }
    if (SPI1->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_UDR)) ok = false;
    for (size_t i = 0; ok && i < n; ++i) {
        if (!(SPI1->SR & SPI_SR_RXP)) ok = false;
        else data[i] = *reinterpret_cast<volatile uint8_t*>(&SPI1->RXDR);
    }
    SPI1->CR1 &= ~SPI_CR1_SPE;  // also empties the FIFOs
    port()->BSRR = cs_;
    if (!ok) g_errors = g_errors + 1u;
    return ok;
}

bool Spi1Device::read(uint8_t reg, uint8_t* buf, size_t len) {
    if (len == 0 || len + skip_ > kMax) return false;
    uint8_t d[kMax] = {static_cast<uint8_t>(reg | 0x80u)};
    if (!transfer(d, len + skip_)) return false;
    for (size_t i = 0; i < len; ++i) buf[i] = d[i + skip_];
    return true;
}

bool Spi1Device::write(uint8_t reg, uint8_t value) {
    uint8_t d[2] = {static_cast<uint8_t>(reg & 0x7Fu), value};
    const bool ok = transfer(d, 2);
    delay_us(3);  // the BMI088 needs 2 us between a write and the next access
    return ok;
}

}  // namespace board
