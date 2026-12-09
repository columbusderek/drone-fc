#include "board_h7.hpp"

#include "stm32h7xx.h"

uint32_t SystemCoreClock = 64000000u;  // CMSIS globals (system_stm32h7xx.h); no SystemInit here
uint32_t SystemD2Clock = 64000000u;

namespace board {
namespace {

bool wait_set(volatile uint32_t& reg, uint32_t mask, uint32_t spins = 2000000u) {
    while (spins--) {
        if ((reg & mask) == mask) return true;
    }
    return false;
}

void set_field(volatile uint32_t& reg, uint32_t mask, uint32_t value) {
    reg = (reg & ~mask) | value;
}

}  // namespace

ClockInfo sysclk_init(bool hse_bypass) {
    ClockInfo info;
    info.rev_id = static_cast<uint16_t>((DBGMCU->IDCODE & DBGMCU_IDCODE_REV_ID) >>
                                        DBGMCU_IDCODE_REV_ID_Pos);
    const bool rev_v = info.rev_id >= 0x2003u;

    // 1. Power: LDO on, no bypass (the H743 has no SMPS). CR3 is write-once after reset.
    PWR->CR3 = (PWR->CR3 & ~(PWR_CR3_BYPASS)) | PWR_CR3_LDOEN;
    wait_set(PWR->CSR1, PWR_CSR1_ACTVOSRDY);

    // 2. Voltage scale 1, then VOS0 (overdrive) for 480 MHz on rev V.
    set_field(PWR->D3CR, PWR_D3CR_VOS, 3u << PWR_D3CR_VOS_Pos);
    wait_set(PWR->D3CR, PWR_D3CR_VOSRDY);
    if (rev_v) {
        RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
        (void)RCC->APB4ENR;
        SYSCFG->PWRCR |= SYSCFG_PWRCR_ODEN;
        info.vos0 = wait_set(PWR->D3CR, PWR_D3CR_VOSRDY);
    }

    // 3. HSE 8 MHz.
    if (hse_bypass) RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    info.hse = wait_set(RCC->CR, RCC_CR_HSERDY);
    if (!info.hse) RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYP);

    // 4. PLL1 from an 8 MHz reference (HSE/1 or HSI 64/8): VCO = 8 x N, P = 2, Q = 8, R = 2.
    //    N = 120: VCO 960, P 480, Q 120 (SPI1/SDMMC kernel). Rev Y: N = 100, P 400, Q 100.
    const uint32_t n = rev_v && info.vos0 ? 120u : 100u;
    const uint32_t m = info.hse ? 1u : 8u;
    RCC->CR &= ~RCC_CR_PLL1ON;
    while (RCC->CR & RCC_CR_PLL1RDY) {
    }
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) |
                     (info.hse ? RCC_PLLCKSELR_PLLSRC_HSE : RCC_PLLCKSELR_PLLSRC_HSI) |
                     (m << RCC_PLLCKSELR_DIVM1_Pos);
    RCC->PLL1DIVR = ((n - 1u) << RCC_PLL1DIVR_N1_Pos) | ((2u - 1u) << RCC_PLL1DIVR_P1_Pos) |
                    ((8u - 1u) << RCC_PLL1DIVR_Q1_Pos) | ((2u - 1u) << RCC_PLL1DIVR_R1_Pos);
    RCC->PLL1FRACR = 0u;
    // Input range 3 (8-16 MHz), wide VCO, integer mode, P/Q/R outputs on.
    RCC->PLLCFGR = (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL |
                                     RCC_PLLCFGR_PLL1FRACEN)) |
                   (3u << RCC_PLLCFGR_PLL1RGE_Pos) | RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_DIVQ1EN |
                   RCC_PLLCFGR_DIVR1EN;
    RCC->CR |= RCC_CR_PLL1ON;
    if (!wait_set(RCC->CR, RCC_CR_PLL1RDY)) return info;  // stay on HSI 64 MHz

    // 5. Flash: 4 wait states, programming delay 2 (AXI clock up to 240 MHz, VOS0/VOS1).
    FLASH->ACR = (FLASH->ACR & ~(FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ)) | 4u |
                 (2u << FLASH_ACR_WRHIGHFREQ_Pos);
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != 4u) {
    }

    // 6. Bus dividers before the switch: CPU /1, AHB /2, APB1/2/3/4 /2.
    RCC->D1CFGR = (8u << RCC_D1CFGR_HPRE_Pos) | (4u << RCC_D1CFGR_D1PPRE_Pos);
    RCC->D2CFGR = (4u << RCC_D2CFGR_D2PPRE1_Pos) | (4u << RCC_D2CFGR_D2PPRE2_Pos);
    RCC->D3CFGR = (4u << RCC_D3CFGR_D3PPRE_Pos);

    // 7. Switch SYSCLK to PLL1P.
    set_field(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_PLL1);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL1) {
    }

    info.sysclk_hz = 8000000u * n / 2u;
    info.hclk_hz = info.sysclk_hz / 2u;
    info.pclk1_hz = info.hclk_hz / 2u;
    SystemCoreClock = info.sysclk_hz;
    SystemD2Clock = info.hclk_hz;
    return info;
}

void caches_init() {
    SCB_EnableICache();
    SCB_EnableDCache();
}

void cycles_init() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;  // unlock the DWT registers (needed on the M7 without a debugger)
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

}  // namespace board
