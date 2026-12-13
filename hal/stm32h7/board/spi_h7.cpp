#include "spi_h7.hpp"

#include "board_h7.hpp"
#include "stm32h7xx.h"

namespace board {

void Spi4Bus::init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI4EN;
    (void)RCC->APB2ENR;
    GPIOE->BSRR = 1u << 4;  // CS high before the pin becomes an output
    GPIOE->MODER = (GPIOE->MODER & ~(3u << 8)) | (1u << 8);
    pin_af(GPIOE, 2u, 5u);
    pin_af(GPIOE, 5u, 5u, false, Pull::Down);  // no sensor: reads 0x00
    pin_af(GPIOE, 6u, 5u);
    // Slowest edges on SCK, CS and MOSI. On the rig's jumper wires the next setting up (01) makes
    // every read fail at any clock, 468 kHz to 7.5 MHz; with 00 they are right up to 3.75 MHz
    // (2026-12-13). Most likely ringing that the sensor counts as extra clocks.
    GPIOE->OSPEEDR &= ~((3u << 4) | (3u << 8) | (3u << 12));
    // Kernel clock rcc_pclk2 (SPI45SEL reset value), 120 MHz.
    SPI4->CR1 = SPI_CR1_SSI;  // before MASTER, or the SPI sees another master (mode fault)
    SPI4->CFG1 = (5u << SPI_CFG1_MBR_Pos) | (7u << SPI_CFG1_DSIZE_Pos);  // /64, 8 bits
    SPI4->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_AFCNTR;       // mode 0, pins held idle
}

bool Spi4Bus::transfer(uint8_t* data, size_t n) {
    SPI4->IFCR = 0xFF8u;  // clear every flag
    SPI4->CR2 = static_cast<uint32_t>(n);
    GPIOE->BSRR = 1u << 4 << 16;  // CS low
    SPI4->CR1 |= SPI_CR1_SPE;
    for (size_t i = 0; i < n; ++i) {
        *reinterpret_cast<volatile uint8_t*>(&SPI4->TXDR) = data[i];
    }
    SPI4->CR1 |= SPI_CR1_CSTART;
    const uint32_t t0 = tim5_now_us();
    bool ok = true;
    while (!(SPI4->SR & SPI_SR_EOT)) {
        if (tim5_now_us() - t0 > 2000u) {  // 8 bytes take 34 us
            ok = false;
            break;
        }
    }
    if (SPI4->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_UDR)) ok = false;
    for (size_t i = 0; ok && i < n; ++i) {
        if (!(SPI4->SR & (SPI_SR_RXP))) ok = false;
        else data[i] = *reinterpret_cast<volatile uint8_t*>(&SPI4->RXDR);
    }
    SPI4->CR1 &= ~SPI_CR1_SPE;  // also empties the FIFOs
    GPIOE->BSRR = 1u << 4;      // CS high
    delay_us(2);                // and stays high a moment between transfers
    if (!ok) ++errors_;
    return ok;
}

bool Spi4Bus::read(uint8_t reg, uint8_t* buf, size_t len) {
    if (len == 0 || len >= kFifo) return false;
    uint8_t d[kFifo] = {static_cast<uint8_t>(reg | 0x80u)};
    if (!transfer(d, len + 1)) return false;
    for (size_t i = 0; i < len; ++i) buf[i] = d[i + 1];
    return true;
}

bool Spi4Bus::write(uint8_t reg, uint8_t value) {
    uint8_t d[2] = {static_cast<uint8_t>(reg & 0x7Fu), value};
    return transfer(d, 2);
}

}  // namespace board
