#include "uart_gps_h7.hpp"

#include "board_h7.hpp"
#include "stm32h7xx.h"

namespace board {

void GpsUart::init(uint32_t kernel_hz, uint8_t irq_priority) {
    kernel_hz_ = kernel_hz;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    RCC->APB1LENR |= RCC_APB1LENR_UART4EN;
    (void)RCC->APB1LENR;
    pin_af(GPIOD, 0u, 8u, false, Pull::Up);  // idle high while nothing is connected
    pin_af(GPIOD, 1u, 8u);
    GPIOD->OSPEEDR &= ~(3u << 2);  // slow edges on the jumper wire
    NVIC_SetPriority(UART4_IRQn, irq_priority);
}

void GpsUart::set_baud(uint32_t baud) {
    NVIC_DisableIRQ(UART4_IRQn);
    if (UART4->CR1 & USART_CR1_UE) {
        const uint32_t t0 = tim5_now_us();
        while (!(UART4->ISR & USART_ISR_TC) && tim5_now_us() - t0 < 20000u) {}
    }
    UART4->CR1 = 0u;
    UART4->BRR = (kernel_hz_ + baud / 2u) / baud;  // kernel clock rcc_pclk1 (reset value)
    UART4->ICR = 0xFFFFFFFFu;
    UART4->CR1 = USART_CR1_FIFOEN | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
    NVIC_EnableIRQ(UART4_IRQn);
}

void GpsUart::write(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        const uint32_t t0 = tim5_now_us();
        while (!(UART4->ISR & USART_ISR_TXE_TXFNF)) {
            if (tim5_now_us() - t0 > 20000u) return;
        }
        UART4->TDR = data[i];
    }
}

}  // namespace board
