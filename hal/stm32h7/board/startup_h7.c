// Reset, vector table and fault handlers for the STM32H743/H753 (Cortex-M7).
//
// Written in C for the designated initializers in the vector table. Nothing here touches a
// motor output: on rev A the fault path must call MotorOutput::stop() first (see AGENTS.md),
// which board_fault() will do once DShot exists. Until then a fault lights the red LED and
// stops.
#include <stdint.h>

#include "stm32h7xx.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _saxi_bss, _eaxi_bss, _estack;
void __libc_init_array(void);
int main(void);
void board_fault(uint32_t code);  // board_h7.cpp; never returns

// newlib's __libc_init_array calls _init; there is no OS underneath.
void _init(void) {}
void _fini(void) {}

// Runs with the FPU already enabled (Reset_Handler does that before any C code).
__attribute__((noreturn, used)) void reset_c(void) {
    for (uint32_t *src = &_sidata, *dst = &_sdata; dst < &_edata;) *dst++ = *src++;
    for (uint32_t* dst = &_sbss; dst < &_ebss;) *dst++ = 0u;
    for (uint32_t* dst = &_saxi_bss; dst < &_eaxi_bss;) *dst++ = 0u;
    __libc_init_array();
    main();
    board_fault(0xDEADu);  // main must not return
    for (;;) {
    }
}

// Enables the FPU (CP10/CP11 full access) in assembly, so that no compiler-generated
// floating-point instruction can run before it, then jumps to reset_c.
__attribute__((naked, noreturn)) void Reset_Handler(void) {
    __asm volatile(
        "ldr r0, =0xE000ED88 \n"  // SCB->CPACR
        "ldr r1, [r0]        \n"
        "orr r1, r1, #0xF00000\n"
        "str r1, [r0]        \n"
        "dsb                 \n"
        "isb                 \n"
        "b reset_c           \n"
        ".ltorg              \n");
}

static void fault(uint32_t code) { board_fault(code); }

void NMI_Handler(void) { fault(2u); }
void HardFault_Handler(void) { fault(3u); }
void MemManage_Handler(void) { fault(4u); }
void BusFault_Handler(void) { fault(5u); }
void UsageFault_Handler(void) { fault(6u); }
// An interrupt was enabled without a handler.
void Default_Handler(void) { fault(0x100u + (SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk)); }

// Handlers the board code may define; until then they fall back to Default_Handler.
#define WEAK_IRQ(name) void name(void) __attribute__((weak, alias("Default_Handler")))
WEAK_IRQ(SVC_Handler);
WEAK_IRQ(DebugMon_Handler);
WEAK_IRQ(PendSV_Handler);
WEAK_IRQ(SysTick_Handler);
WEAK_IRQ(TIM6_DAC_IRQHandler);
WEAK_IRQ(EXTI3_IRQHandler);
WEAK_IRQ(EXTI9_5_IRQHandler);
WEAK_IRQ(USART3_IRQHandler);
WEAK_IRQ(USART6_IRQHandler);
WEAK_IRQ(UART4_IRQHandler);
WEAK_IRQ(I2C1_EV_IRQHandler);
WEAK_IRQ(I2C1_ER_IRQHandler);
WEAK_IRQ(OTG_FS_IRQHandler);

typedef void (*vector_t)(void);
#define IRQ(n) (16 + (n))
#define VECTORS (16 + WAKEUP_PIN_IRQn + 1)

// GCC range initializer fills every slot, then the named ones override it.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
__attribute__((section(".isr_vector"), used)) const vector_t g_vectors[VECTORS] = {
    [0 ... VECTORS - 1] = Default_Handler,
    [0] = (vector_t)(uintptr_t)&_estack,
    [1] = Reset_Handler,
    [2] = NMI_Handler,
    [3] = HardFault_Handler,
    [4] = MemManage_Handler,
    [5] = BusFault_Handler,
    [6] = UsageFault_Handler,
    [7] = 0, [8] = 0, [9] = 0, [10] = 0,
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [13] = 0,
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,
    [IRQ(TIM6_DAC_IRQn)] = TIM6_DAC_IRQHandler,
    [IRQ(EXTI3_IRQn)] = EXTI3_IRQHandler,
    [IRQ(EXTI9_5_IRQn)] = EXTI9_5_IRQHandler,
    [IRQ(USART3_IRQn)] = USART3_IRQHandler,
    [IRQ(USART6_IRQn)] = USART6_IRQHandler,
    [IRQ(UART4_IRQn)] = UART4_IRQHandler,
    [IRQ(I2C1_EV_IRQn)] = I2C1_EV_IRQHandler,
    [IRQ(I2C1_ER_IRQn)] = I2C1_ER_IRQHandler,
    [IRQ(OTG_FS_IRQn)] = OTG_FS_IRQHandler,
};
#pragma GCC diagnostic pop
