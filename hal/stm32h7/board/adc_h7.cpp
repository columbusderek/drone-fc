#include "adc_h7.hpp"

#include "board_h7.hpp"
#include "stm32h7xx.h"

namespace board {
namespace {

// CR bits that act when written as 1: never write them back by accident.
constexpr uint32_t kCrActions = ADC_CR_ADCAL | ADC_CR_JADSTP | ADC_CR_ADSTP | ADC_CR_JADSTART |
                                ADC_CR_ADSTART | ADC_CR_ADDIS | ADC_CR_ADEN;
void cr_set(ADC_TypeDef* a, uint32_t bits) { a->CR = (a->CR & ~kCrActions) | bits; }

bool g_ok = false;

template <typename F>
bool wait_for(F done, uint32_t timeout_us) {
    const uint32_t t0 = tim5_now_us();
    while (!done()) {
        if (tim5_now_us() - t0 > timeout_us) return false;
    }
    return true;
}

bool start(ADC_TypeDef* a) {
    a->CR &= ~(kCrActions | ADC_CR_DEEPPWD);
    cr_set(a, ADC_CR_ADVREGEN);
    delay_us(20);
    // 16 MHz in (HSI / 4), halved inside rev V chips: boost range 1 (6.25 to 12.5 MHz).
    a->CR = (a->CR & ~(kCrActions | ADC_CR_BOOST | ADC_CR_ADCALDIF)) | ADC_CR_BOOST_0 | ADC_CR_ADCALLIN;
    cr_set(a, ADC_CR_ADCAL);
    if (!wait_for([a] { return (a->CR & ADC_CR_ADCAL) == 0u; }, 100000u)) return false;
    a->ISR = ADC_ISR_ADRDY;
    cr_set(a, ADC_CR_ADEN);
    if (!wait_for([a] { return (a->ISR & ADC_ISR_ADRDY) != 0u; }, 10000u)) return false;
    a->CFGR = (a->CFGR & ~ADC_CFGR_RES) | ADC_CFGR_OVRMOD;  // 16 bits, single conversions
    return true;
}

bool convert(ADC_TypeDef* a, uint32_t ch, uint32_t& raw) {
    a->PCSEL |= 1u << ch;
    volatile uint32_t& smpr = ch < 10u ? a->SMPR1 : a->SMPR2;
    smpr |= 7u << (3u * (ch % 10u));  // longest sampling, 810 cycles: high-impedance dividers
    a->SQR1 = ch << ADC_SQR1_SQ1_Pos;
    a->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    cr_set(a, ADC_CR_ADSTART);
    if (!wait_for([a] { return (a->ISR & ADC_ISR_EOC) != 0u; }, 2000u)) return false;
    raw = a->DR;
    return true;
}

void analog(GPIO_TypeDef* port, uint32_t pin) {
    port->PUPDR &= ~(3u << (2u * pin));
    port->MODER |= 3u << (2u * pin);
}

}  // namespace

bool adc_init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_ADC3EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
    (void)RCC->AHB1ENR;
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | RCC_D3CCIPR_ADCSEL_1;  // per_ck = HSI 64 MHz
    analog(GPIOC, 0u);
    analog(GPIOB, 1u);
    analog(GPIOB, 0u);
    // PC3_C is a direct analog pad: its switch to PC3 is open after reset and stays open.
    ADC12_COMMON->CCR = 2u << ADC_CCR_PRESC_Pos;                  // / 4
    ADC3_COMMON->CCR = (2u << ADC_CCR_PRESC_Pos) | ADC_CCR_VREFEN;
    g_ok = start(ADC1) && start(ADC3);
    return g_ok;
}

Volts adc_read() {
    Volts v;
    uint32_t ref = 0, v5 = 0, bat = 0, jet = 0, cur = 0;
    if (!g_ok || !convert(ADC3, 19u, ref) || !convert(ADC3, 1u, v5) || !convert(ADC1, 10u, bat) ||
        !convert(ADC1, 9u, jet) || !convert(ADC1, 5u, cur) || ref == 0u)
        return v;
    const uint32_t cal = *reinterpret_cast<const volatile uint16_t*>(0x1FF1E860u);  // at 3.3 V, 16 bits
    v.v3v3 = 3.3f * static_cast<float>(cal) / static_cast<float>(ref);
    const float lsb = v.v3v3 / 65536.0f;
    v.v5 = static_cast<float>(v5) * lsb * 2.0f;
    v.battery = static_cast<float>(bat) * lsb * 11.0f;
    v.jetson = static_cast<float>(jet) * lsb * (112.0f / 12.0f);
    v.current_pin = static_cast<float>(cur) * lsb;
    v.ok = true;
    return v;
}

}  // namespace board
