// STM32H7 board support shared by the D0 bring-up and later stages.
#pragma once

#include <cstdint>

#include "hal/hal.hpp"
#include "stm32h7xx.h"

namespace board {

// What sysclk_init() ended up with; logged at boot.
struct ClockInfo {
    uint32_t sysclk_hz = 64000000;  // HSI after reset
    uint32_t hclk_hz = 64000000;
    uint32_t pclk1_hz = 64000000;   // APB1 (USART3, TIM5/6 run at 2 x this when divided)
    uint16_t rev_id = 0;            // DBGMCU REV_ID: 0x1003 = rev Y, 0x2003 = rev V
    bool hse = false;               // false: HSE never came up, PLL runs from HSI
    bool vos0 = false;              // overdrive on (rev V only)
};

// Clock tree from FC_HARDWARE §2.3: PLL1 VCO 960 MHz, CPU 480 MHz, AXI/AHB 240, APBx 120.
// Rev Y silicon (no VOS0) runs at 400 MHz instead. HSE is 8 MHz: bypass on the Nucleo (ST-LINK
// MCO), crystal on rev A. If HSE does not start, PLL1 runs from HSI/8 at the same 8 MHz.
ClockInfo sysclk_init(bool hse_bypass);

// I-cache and D-cache on. Call once, before anything uses DMA.
void caches_init();

// DWT cycle counter (CPU clock). Free-running uint32, wraps every 8.9 s at 480 MHz.
void cycles_init();
inline uint32_t cycles() { return *reinterpret_cast<volatile uint32_t*>(0xE0001004u); }

// TIM5: 32-bit free-running 1 MHz system time base (hal::Clock), FC_HARDWARE §2.4.
class Tim5Clock final : public hal::Clock {
public:
    void init(const ClockInfo& clk);
    uint32_t now_us() override;
};
uint32_t tim5_now_us();  // the same counter, for code that wants a plain function pointer

// USART3 on PD8/PD9: the ST-LINK virtual COM port on the Nucleo, J_SYNC on rev A.
// Polled transmit from the background loop only, never from an interrupt.
void log_init(const ClockInfo& clk, uint32_t baud);
void log_write(const char* s);

// GPIO helpers. Port registers come from the CMSIS header (GPIO_TypeDef).
enum class Pull : uint32_t { None = 0, Up = 1, Down = 2 };
void pin_af(GPIO_TypeDef* port, uint32_t pin, uint32_t af, bool open_drain = false,
            Pull pull = Pull::None);
void pin_output(GPIO_TypeDef* port, uint32_t pin);
void pin_input(GPIO_TypeDef* port, uint32_t pin, Pull pull);

// Busy waits on TIM5 (init code only; TIM5 must be running).
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

// User LEDs. Nucleo: LD1 green PB0, LD3 red PB14 (LD2 on PE1 is left alone: rev A uses PE1 as
// UART8_TX). Rev A (FC_BOARD_REV_A defined): green PB15, red PA10.
void leds_init();
void led_green(bool on);
void led_red(bool on);

}  // namespace board

// Fault path, called from the startup code: (rev A: motors stop first), red LED on, halt.
extern "C" [[noreturn]] void board_fault(uint32_t code);
