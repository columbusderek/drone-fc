// Small peripherals for bring-up: TIM5 time base, USART3 log, user LEDs, fault path.
#include "board_h7.hpp"

#include "stm32h7xx.h"

namespace board {

void pin_af(GPIO_TypeDef* port, uint32_t pin, uint32_t af, bool open_drain, Pull pull) {
    if (open_drain) port->OTYPER |= 1u << pin;
    else port->OTYPER &= ~(1u << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3u << (2u * pin))) | (1u << (2u * pin));
    port->PUPDR = (port->PUPDR & ~(3u << (2u * pin))) | (static_cast<uint32_t>(pull) << (2u * pin));
    volatile uint32_t& afr = port->AFR[pin >> 3];
    const uint32_t shift = 4u * (pin & 7u);
    afr = (afr & ~(0xFu << shift)) | (af << shift);
    port->MODER = (port->MODER & ~(3u << (2u * pin))) | (2u << (2u * pin));
}

void pin_output(GPIO_TypeDef* port, uint32_t pin) {
    port->BSRR = 1u << (pin + 16u);  // low first
    port->MODER = (port->MODER & ~(3u << (2u * pin))) | (1u << (2u * pin));
}

void pin_input(GPIO_TypeDef* port, uint32_t pin, Pull pull) {
    port->PUPDR = (port->PUPDR & ~(3u << (2u * pin))) | (static_cast<uint32_t>(pull) << (2u * pin));
    port->MODER &= ~(3u << (2u * pin));
}

void delay_us(uint32_t us) {
    const uint32_t t0 = tim5_now_us();
    while (tim5_now_us() - t0 < us) {
    }
}
void delay_ms(uint32_t ms) { delay_us(ms * 1000u); }

void Tim5Clock::init(const ClockInfo& clk) {
    RCC->APB1LENR |= RCC_APB1LENR_TIM5EN;
    (void)RCC->APB1LENR;
    // Timer kernel clock = 2 x PCLK1 while the APB1 divider is not 1.
    const uint32_t tim_hz = clk.sysclk_hz == clk.pclk1_hz ? clk.pclk1_hz : 2u * clk.pclk1_hz;
    TIM5->CR1 = 0u;
    TIM5->PSC = tim_hz / 1000000u - 1u;
    TIM5->ARR = 0xFFFFFFFFu;
    TIM5->CNT = 0u;
    TIM5->EGR = TIM_EGR_UG;  // load the prescaler now
    TIM5->SR = 0u;
    TIM5->CR1 = TIM_CR1_CEN;
}

uint32_t Tim5Clock::now_us() { return TIM5->CNT; }
uint32_t tim5_now_us() { return TIM5->CNT; }

void log_init(const ClockInfo& clk, uint32_t baud) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
    (void)RCC->APB1LENR;
    pin_af(GPIOD, 8u, 7u);  // USART3_TX
    pin_af(GPIOD, 9u, 7u);  // USART3_RX
    USART3->CR1 = 0u;
    // Kernel clock: rcc_pclk1 (USART234578SEL reset value). 16x oversampling.
    USART3->BRR = (clk.pclk1_hz + baud / 2u) / baud;
    USART3->CR1 = USART_CR1_TE | USART_CR1_UE;
}

void log_write(const char* s) {
    for (; *s; ++s) {
        if (*s == '\n') {
            while (!(USART3->ISR & USART_ISR_TXE_TXFNF)) {
            }
            USART3->TDR = '\r';
        }
        while (!(USART3->ISR & USART_ISR_TXE_TXFNF)) {
        }
        USART3->TDR = static_cast<uint8_t>(*s);
    }
}

#if defined(FC_BOARD_REV_A)
// Rev A: green PB15, red PA10, each through 1k to ground.
GPIO_TypeDef* const kRedPort = GPIOA;
constexpr uint32_t kGreen = 15u, kRed = 10u;
#else
// Nucleo: green LD1 PB0, red LD3 PB14.
GPIO_TypeDef* const kRedPort = GPIOB;
constexpr uint32_t kGreen = 0u, kRed = 14u;
#endif

void leds_init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN;
    (void)RCC->AHB4ENR;
    pin_output(GPIOB, kGreen);
    pin_output(kRedPort, kRed);
}

void led_green(bool on) { GPIOB->BSRR = on ? (1u << kGreen) : (1u << (kGreen + 16u)); }
void led_red(bool on) { kRedPort->BSRR = on ? (1u << kRed) : (1u << (kRed + 16u)); }

}  // namespace board

// Last fault code, for the debugger: 3 = HardFault, 0x100 + n = unhandled vector n.
extern "C" {
__attribute__((used)) volatile uint32_t g_fault_code = 0;
}

extern "C" void board_fault(uint32_t code) {
    __disable_irq();
    // Rev A: MotorOutput::stop() goes here, before anything else.
    board::leds_init();
    board::led_red(true);
    g_fault_code = code;
    for (;;) {
        __NOP();
    }
}
