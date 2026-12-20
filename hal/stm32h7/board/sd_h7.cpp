#include "sd_h7.hpp"

#include "board_h7.hpp"
#include "stm32h7xx.h"

namespace board {
namespace {

constexpr uint32_t kBlock = 512;
constexpr uint32_t kCmdErrors = SDMMC_STA_CTIMEOUT | SDMMC_STA_CCRCFAIL;
constexpr uint32_t kDataErrors = SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_TXUNDERR |
                                 SDMMC_STA_RXOVERR | SDMMC_STA_IDMATE;

// The SDMMC's own DMA reaches AXI SRAM, not DTCM. Whole cache lines, so cleaning or invalidating
// them touches nothing else.
struct alignas(32) Block {
    uint32_t w[kBlock / 4];
};
__attribute__((section(".axi_bss"))) Block g_io;
__attribute__((section(".axi_bss"))) Block g_old;

uint32_t g_rca = 0, g_blocks = 0, g_error = 0;
bool g_up = false;

enum class Resp : uint8_t { None, Short, ShortNoCrc, Long };

bool command(uint32_t index, uint32_t arg, Resp resp, uint32_t extra = 0) {
    SDMMC1->ICR = 0xFFFFFFFFu;
    SDMMC1->ARG = arg;
    uint32_t wait = 0;
    if (resp == Resp::Short) wait = SDMMC_CMD_WAITRESP_0;
    if (resp == Resp::ShortNoCrc) wait = SDMMC_CMD_WAITRESP_1;
    if (resp == Resp::Long) wait = SDMMC_CMD_WAITRESP_0 | SDMMC_CMD_WAITRESP_1;
    SDMMC1->CMD = index | wait | extra | SDMMC_CMD_CPSMEN;
    const uint32_t done = resp == Resp::None ? SDMMC_STA_CMDSENT : SDMMC_STA_CMDREND;
    const uint32_t t0 = tim5_now_us();
    for (;;) {
        const uint32_t sta = SDMMC1->STA;
        if (sta & kCmdErrors) {
            g_error = sta;
            return false;
        }
        if (sta & done) return true;
        if (tim5_now_us() - t0 > 10000u) {
            g_error = sta;
            return false;
        }
    }
}

bool app_command(uint32_t index, uint32_t arg, Resp resp) {
    return command(55, g_rca << 16, Resp::Short) && command(index, arg, resp);
}

bool wait_ready() {  // the card is back in its transfer state: the last write is finished
    const uint32_t t0 = tim5_now_us();
    while (tim5_now_us() - t0 < 500000u) {
        if (!command(13, g_rca << 16, Resp::Short)) return false;
        const uint32_t r = SDMMC1->RESP1;
        if ((r & (1u << 8)) && ((r >> 9) & 0xFu) == 4u) return true;
    }
    return false;
}

bool transfer(uint32_t lba, bool read) {
    const int32_t size = static_cast<int32_t>(kBlock);
    if (read) SCB_CleanInvalidateDCache_by_Addr(g_io.w, size);
    else SCB_CleanDCache_by_Addr(g_io.w, size);
    SDMMC1->DCTRL = 0u;
    SDMMC1->DTIMER = 10000000u;  // 0.5 s at 20 MHz
    SDMMC1->DLEN = kBlock;
    SDMMC1->IDMABASE0 = reinterpret_cast<uint32_t>(g_io.w);
    SDMMC1->IDMACTRL = SDMMC_IDMA_IDMAEN;
    SDMMC1->DCTRL = (9u << SDMMC_DCTRL_DBLOCKSIZE_Pos) | (read ? SDMMC_DCTRL_DTDIR : 0u);
    bool ok = command(read ? 17u : 24u, lba, Resp::Short, SDMMC_CMD_CMDTRANS);
    const uint32_t t0 = tim5_now_us();
    while (ok) {
        const uint32_t sta = SDMMC1->STA;
        if (sta & kDataErrors || tim5_now_us() - t0 > 600000u) {
            g_error = sta;
            ok = false;
        } else if (sta & SDMMC_STA_DATAEND) {
            break;
        }
    }
    SDMMC1->IDMACTRL = 0u;
    SDMMC1->DCTRL = ok ? 0u : SDMMC_DCTRL_FIFORST;
    SDMMC1->ICR = 0xFFFFFFFFu;
    if (read) SCB_InvalidateDCache_by_Addr(g_io.w, size);
    return wait_ready() && ok;
}

}  // namespace

const char* to_string(SdStatus s) {
    switch (s) {
        case SdStatus::Ok: return "ok";
        case SdStatus::NoCard: return "no card";
        case SdStatus::NoAnswer: return "card does not answer";
        case SdStatus::OldCard: return "card of 2 GB or less: not supported";
        case SdStatus::BusWidth: return "4-bit mode refused";
        case SdStatus::ReadFail: return "read failed";
        case SdStatus::WriteFail: return "write failed";
        case SdStatus::Mismatch: return "read back differs from what was written";
        case SdStatus::NotRestored: return "old contents of the test block were NOT put back";
    }
    return "?";
}

bool sd_card_in() {  // PD15: 10k to 3V3, closed to ground by the card
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    (void)RCC->AHB4ENR;
    pin_input(GPIOD, 15u, Pull::Up);
    delay_us(20);
    return (GPIOD->IDR & (1u << 15)) == 0u;
}

uint32_t sd_size_mb() { return g_blocks / 2048u; }
uint32_t sd_last_error() { return g_error; }

SdStatus sd_start() {
    g_up = false;
    g_error = 0;
    if (!sd_card_in()) return SdStatus::NoCard;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    RCC->AHB3ENR |= RCC_AHB3ENR_SDMMC1EN;
    (void)RCC->AHB3ENR;
    RCC->AHB3RSTR |= RCC_AHB3RSTR_SDMMC1RST;
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_SDMMC1RST;
    for (uint32_t pin = 8; pin <= 12; ++pin) pin_af(GPIOC, pin, 12u, false, pin == 12u ? Pull::None : Pull::Up);
    pin_af(GPIOD, 2u, 12u, false, Pull::Up);

    // Kernel clock pll1_q (SDMMCSEL reset value), 120 MHz; the bus runs at 120 / (2 x CLKDIV).
    SDMMC1->CLKCR = 150u | SDMMC_CLKCR_HWFC_EN;  // 400 kHz while identifying
    SDMMC1->POWER = SDMMC_POWER_PWRCTRL;
    delay_ms(2);  // the card wants 74 clocks first

    g_rca = 0;
    (void)command(0, 0, Resp::None);
    if (!command(8, 0x1AAu, Resp::Short)) return SdStatus::NoAnswer;  // 2.7-3.6 V, pattern 0xAA
    bool high_capacity = false, ready = false;
    const uint32_t t0 = tim5_now_us();
    while (!ready && tim5_now_us() - t0 < 1000000u) {
        if (!app_command(41, 0x40FF8000u, Resp::ShortNoCrc)) return SdStatus::NoAnswer;
        const uint32_t ocr = SDMMC1->RESP1;
        ready = (ocr & 0x80000000u) != 0u;
        high_capacity = (ocr & 0x40000000u) != 0u;
    }
    if (!ready) return SdStatus::NoAnswer;
    if (!high_capacity) return SdStatus::OldCard;
    if (!command(2, 0, Resp::Long) || !command(3, 0, Resp::Short)) return SdStatus::NoAnswer;
    g_rca = SDMMC1->RESP1 >> 16;
    if (!command(9, g_rca << 16, Resp::Long)) return SdStatus::NoAnswer;
    // CSD version 2: size field in bits 69:48, in units of 512 KB.
    g_blocks = ((((SDMMC1->RESP2 & 0x3Fu) << 16) | (SDMMC1->RESP3 >> 16)) + 1u) * 1024u;
    if (!command(7, g_rca << 16, Resp::Short) || !wait_ready()) return SdStatus::NoAnswer;
    if (!app_command(6, 2, Resp::Short)) return SdStatus::BusWidth;
    SDMMC1->CLKCR = 3u | SDMMC_CLKCR_WIDBUS_0 | SDMMC_CLKCR_HWFC_EN;  // 20 MHz, 4 bits
    if (!transfer(0, true)) return SdStatus::ReadFail;
    g_up = true;
    return SdStatus::Ok;
}

SdStatus sd_write_test() {
    if (!g_up || !sd_card_in()) return SdStatus::NoCard;
    const uint32_t lba = g_blocks - 4096u;  // 2 MB before the end
    if (!transfer(lba, true)) return SdStatus::ReadFail;
    for (uint32_t i = 0; i < kBlock / 4; ++i) g_old.w[i] = g_io.w[i];

    uint32_t x = 0x5EED1234u ^ tim5_now_us();
    const uint32_t seed = x;
    const auto next = [&x] {  // xorshift: every data line toggles, nothing repeats
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x;
    };
    for (uint32_t& w : g_io.w) w = next();
    SdStatus st = transfer(lba, false) ? SdStatus::Ok : SdStatus::WriteFail;
    if (st == SdStatus::Ok) {
        for (uint32_t& w : g_io.w) w = 0;
        if (!transfer(lba, true)) st = SdStatus::ReadFail;
        x = seed;
        for (uint32_t i = 0; st == SdStatus::Ok && i < kBlock / 4; ++i) {
            if (g_io.w[i] != next()) st = SdStatus::Mismatch;
        }
    }
    for (uint32_t i = 0; i < kBlock / 4; ++i) g_io.w[i] = g_old.w[i];
    if (!transfer(lba, false)) return SdStatus::NotRestored;
    return st;
}

}  // namespace board
