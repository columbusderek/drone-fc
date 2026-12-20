#include "usb_h7.hpp"

#include "board_h7.hpp"
#include "drv/usb_cdc.hpp"
#include "stm32h7xx.h"

namespace board {
namespace {

using drv::UsbCdc;
using Kind = UsbCdc::Reply::Kind;

constexpr uint32_t kBase = USB2_OTG_FS_PERIPH_BASE;
USB_OTG_GlobalTypeDef* const G = USB2_OTG_FS;
USB_OTG_DeviceTypeDef* dev() { return reinterpret_cast<USB_OTG_DeviceTypeDef*>(kBase + USB_OTG_DEVICE_BASE); }
USB_OTG_INEndpointTypeDef* in(uint32_t ep) {
    return reinterpret_cast<USB_OTG_INEndpointTypeDef*>(kBase + USB_OTG_IN_ENDPOINT_BASE + ep * 0x20u);
}
USB_OTG_OUTEndpointTypeDef* out(uint32_t ep) {
    return reinterpret_cast<USB_OTG_OUTEndpointTypeDef*>(kBase + USB_OTG_OUT_ENDPOINT_BASE + ep * 0x20u);
}
volatile uint32_t& fifo(uint32_t ep) {
    return *reinterpret_cast<volatile uint32_t*>(kBase + USB_OTG_FIFO_BASE + ep * USB_OTG_FIFO_SIZE);
}

// FIFO RAM, in words (1024 in total).
constexpr uint32_t kRxWords = 128, kEp0Words = 32, kDataWords = 64, kNotifyWords = 16;

UsbCdc g_cdc;
bool g_attached = false;
volatile uint32_t g_resets = 0;

// Endpoint 0.
uint8_t g_setup[8];
uint8_t g_ep0_rx[64];
uint32_t g_ep0_rx_len = 0;
const uint8_t* g_tx0 = nullptr;
uint32_t g_tx0_left = 0;
bool g_tx0_zlp = false, g_rx0_wanted = false;

// Ring buffers. Output: the background adds at head, the interrupt takes from tail.
constexpr uint32_t kTx = 16384, kRx = 64;
__attribute__((section(".axi_bss"))) char g_tx[kTx];
volatile uint32_t g_head = 0, g_tail = 0;  // free-running
volatile bool g_tx_busy = false;
uint32_t g_dropped = 0;
volatile uint8_t g_rx[kRx];
volatile uint32_t g_rx_head = 0, g_rx_tail = 0;

void fifo_write(uint32_t ep, const uint8_t* d, uint32_t n) {
    for (uint32_t i = 0; i < n; i += 4u) {
        uint32_t w = 0;
        for (uint32_t k = 0; k < 4u && i + k < n; ++k) w |= static_cast<uint32_t>(d[i + k]) << (8u * k);
        fifo(ep) = w;
    }
}

void send_packet(uint32_t ep, const uint8_t* d, uint32_t n) {
    in(ep)->DIEPTSIZ = (1u << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | n;
    in(ep)->DIEPCTL |= USB_OTG_DIEPCTL_CNAK | USB_OTG_DIEPCTL_EPENA;
    fifo_write(ep, d, n);
}

void ep0_receive() {  // the next SETUP, a status packet, or up to 64 bytes of data
    out(0)->DOEPTSIZ = (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos) | (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | 64u;
    out(0)->DOEPCTL |= USB_OTG_DOEPCTL_CNAK | USB_OTG_DOEPCTL_EPENA;
}

void ep0_send_next() {
    const uint32_t n = g_tx0_left < 64u ? g_tx0_left : 64u;
    send_packet(0, g_tx0, n);
    g_tx0 += n;
    g_tx0_left -= n;
}

void data_out_receive() {
    out(UsbCdc::kEpData)->DOEPTSIZ = (1u << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | UsbCdc::kPacket;
    out(UsbCdc::kEpData)->DOEPCTL |= USB_OTG_DOEPCTL_CNAK | USB_OTG_DOEPCTL_EPENA;
}

// Starts the next output packet. Interrupt context, or with the USB interrupt off. At most 63
// bytes: a short packet ends the transfer, so the PC sees it at once without a zero-length one.
void pump() {
    if (g_tx_busy || !g_cdc.port_open() || g_head == g_tail) return;
    uint8_t p[UsbCdc::kPacket];
    uint32_t n = g_head - g_tail;
    if (n > UsbCdc::kPacket - 1u) n = UsbCdc::kPacket - 1u;
    for (uint32_t i = 0; i < n; ++i) p[i] = static_cast<uint8_t>(g_tx[(g_tail + i) % kTx]);
    g_tail = g_tail + n;
    g_tx_busy = true;
    send_packet(UsbCdc::kEpData, p, n);
}

void open_endpoints() {
    constexpr uint32_t kActive = USB_OTG_DIEPCTL_SD0PID_SEVNFRM | USB_OTG_DIEPCTL_USBAEP;
    in(UsbCdc::kEpData)->DIEPCTL = kActive | UsbCdc::kPacket | (2u << USB_OTG_DIEPCTL_EPTYP_Pos) |
                                   (static_cast<uint32_t>(UsbCdc::kEpData) << USB_OTG_DIEPCTL_TXFNUM_Pos);
    in(UsbCdc::kEpNotify)->DIEPCTL = kActive | UsbCdc::kNotifyPacket | (3u << USB_OTG_DIEPCTL_EPTYP_Pos) |
                                     (static_cast<uint32_t>(UsbCdc::kEpNotify) << USB_OTG_DIEPCTL_TXFNUM_Pos);
    out(UsbCdc::kEpData)->DOEPCTL = USB_OTG_DOEPCTL_SD0PID_SEVNFRM | USB_OTG_DOEPCTL_USBAEP |
                                    UsbCdc::kPacket | (2u << USB_OTG_DOEPCTL_EPTYP_Pos);
    dev()->DAINTMSK |= (1u << UsbCdc::kEpData) | (1u << (16u + UsbCdc::kEpData));
    g_tx_busy = false;
    data_out_receive();
}

void handle_setup() {
    g_rx0_wanted = false;
    g_tx0_left = 0;
    g_tx0_zlp = false;
    const bool was_configured = g_cdc.configured();
    const UsbCdc::Reply r = g_cdc.setup(g_setup);
    // This peripheral takes the new address before the status packet, not after it.
    dev()->DCFG = (dev()->DCFG & ~USB_OTG_DCFG_DAD) |
                  (static_cast<uint32_t>(g_cdc.address()) << USB_OTG_DCFG_DAD_Pos);
    if (g_cdc.configured() && !was_configured) open_endpoints();
    switch (const uint8_t ep = g_cdc.take_cleared_halt()) {
        case 0: break;
        case UsbCdc::kEpData: out(UsbCdc::kEpData)->DOEPCTL |= USB_OTG_DOEPCTL_SD0PID_SEVNFRM; break;
        default: in(ep & 0x3u)->DIEPCTL |= USB_OTG_DIEPCTL_SD0PID_SEVNFRM; break;
    }
    switch (r.kind) {
        case Kind::Stall:
            in(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;  // cleared by the next SETUP
            out(0)->DOEPCTL |= USB_OTG_DOEPCTL_STALL;
            break;
        case Kind::Ack: send_packet(0, nullptr, 0); break;
        case Kind::Send:
            g_tx0 = r.data;
            g_tx0_left = r.len;
            g_tx0_zlp = r.zlp;
            ep0_send_next();
            break;
        case Kind::Receive: g_rx0_wanted = true; break;
    }
    ep0_receive();
    pump();
}

void on_bus_reset() {
    g_resets = g_resets + 1u;
    g_cdc.reset();
    g_tx_busy = false;
    g_tx0_left = 0;
    g_rx0_wanted = false;
    dev()->DCTL &= ~USB_OTG_DCTL_RWUSIG;
    G->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | (0x10u << USB_OTG_GRSTCTL_TXFNUM_Pos);  // every TX FIFO
    for (uint32_t spins = 100000u; (G->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) && spins; --spins) {}
    for (uint32_t ep = 0; ep <= UsbCdc::kEpNotify; ++ep) {
        if (ep != 0u) {  // drop whatever was set up before the reset
            if (in(ep)->DIEPCTL & USB_OTG_DIEPCTL_EPENA)
                in(ep)->DIEPCTL = USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SNAK;
            else in(ep)->DIEPCTL = 0u;
            if (out(ep)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) out(ep)->DOEPCTL |= USB_OTG_DOEPCTL_SNAK;
        }
        in(ep)->DIEPINT = 0xFB7Fu;
        out(ep)->DOEPINT = 0xFB7Fu;
    }
    dev()->DAINTMSK = (1u << 0) | (1u << 16);
    dev()->DIEPMSK = USB_OTG_DIEPMSK_XFRCM;
    dev()->DOEPMSK = USB_OTG_DOEPMSK_XFRCM | USB_OTG_DOEPMSK_STUPM;
    dev()->DCFG &= ~USB_OTG_DCFG_DAD;
    ep0_receive();
}

void on_rx_fifo() {
    const uint32_t st = G->GRXSTSP;
    const uint32_t ep = st & 0xFu, n = (st >> 4) & 0x7FFu, kind = (st >> 17) & 0xFu;
    if (kind != 2u && kind != 6u) return;  // only data and SETUP packets carry bytes
    uint32_t w = 0;
    if (kind == 2u && ep == 0u) g_ep0_rx_len = n < sizeof g_ep0_rx ? n : sizeof g_ep0_rx;
    for (uint32_t i = 0; i < n; ++i) {
        if (i % 4u == 0u) w = fifo(0);
        const uint8_t b = static_cast<uint8_t>(w >> (8u * (i % 4u)));
        if (kind == 6u) {
            if (i < sizeof g_setup) g_setup[i] = b;
        } else if (ep == 0u) {
            if (i < sizeof g_ep0_rx) g_ep0_rx[i] = b;
        } else if (g_rx_head - g_rx_tail < kRx) {
            g_rx[g_rx_head % kRx] = b;
            g_rx_head = g_rx_head + 1u;
        }
    }
}

void on_out_endpoints() {
    const uint32_t which = (dev()->DAINT & dev()->DAINTMSK) >> 16;
    if (which & 1u) {
        const uint32_t f = out(0)->DOEPINT;
        out(0)->DOEPINT = f;
        if (f & USB_OTG_DOEPINT_STUP) {
            handle_setup();
        } else if (f & USB_OTG_DOEPINT_XFRC) {
            if (g_rx0_wanted) {
                g_rx0_wanted = false;
                g_cdc.data_out(g_ep0_rx, g_ep0_rx_len);
                send_packet(0, nullptr, 0);
            }
            g_ep0_rx_len = 0;
            ep0_receive();
        }
    }
    if (which & (1u << UsbCdc::kEpData)) {
        const uint32_t f = out(UsbCdc::kEpData)->DOEPINT;
        out(UsbCdc::kEpData)->DOEPINT = f;
        if (f & USB_OTG_DOEPINT_XFRC) data_out_receive();
    }
}

void on_in_endpoints() {
    const uint32_t which = dev()->DAINT & dev()->DAINTMSK & 0xFFFFu;
    if (which & 1u) {
        const uint32_t f = in(0)->DIEPINT;
        in(0)->DIEPINT = f;
        if (f & USB_OTG_DIEPINT_XFRC) {
            if (g_tx0_left) {
                ep0_send_next();
            } else if (g_tx0_zlp) {
                g_tx0_zlp = false;
                send_packet(0, nullptr, 0);
            }
        }
    }
    if (which & (1u << UsbCdc::kEpData)) {
        const uint32_t f = in(UsbCdc::kEpData)->DIEPINT;
        in(UsbCdc::kEpData)->DIEPINT = f;
        if (f & USB_OTG_DIEPINT_XFRC) {
            g_tx_busy = false;
            pump();
        }
    }
}

void irq_off() {
    NVIC_DisableIRQ(OTG_FS_IRQn);
    __DSB();
    __ISB();
}

}  // namespace

void usb_isr() {
    const uint32_t st = G->GINTSTS & G->GINTMSK;
    if (st & USB_OTG_GINTSTS_USBRST) {
        G->GINTSTS = USB_OTG_GINTSTS_USBRST;
        on_bus_reset();
    }
    if (st & USB_OTG_GINTSTS_ENUMDNE) {
        in(0)->DIEPCTL &= ~USB_OTG_DIEPCTL_MPSIZ;  // 0 = 64 bytes on endpoint 0
        dev()->DCTL |= USB_OTG_DCTL_CGINAK;
        G->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
    }
    while (G->GINTSTS & USB_OTG_GINTSTS_RXFLVL) on_rx_fifo();
    if (G->GINTSTS & USB_OTG_GINTSTS_OEPINT) on_out_endpoints();
    if (G->GINTSTS & USB_OTG_GINTSTS_IEPINT) on_in_endpoints();
}

// A PC pulls D+ and D- down with 15k each. Against our own 40k pull-ups that still reads low, so
// this tells a connected data cable from a missing or charge-only one without the USB peripheral.
bool usb_wires() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    pin_input(GPIOA, 11u, Pull::Up);
    pin_input(GPIOA, 12u, Pull::Up);
    delay_ms(2);
    const uint32_t idr = GPIOA->IDR;
    pin_input(GPIOA, 11u, Pull::None);
    pin_input(GPIOA, 12u, Pull::None);
    return (idr & ((1u << 11) | (1u << 12))) == 0u;
}

void usb_regs(uint32_t (&r)[8]) {
    r[0] = G->GCCFG;
    r[1] = G->GOTGCTL;
    r[2] = G->GINTSTS;
    r[3] = dev()->DCTL;
    r[4] = dev()->DSTS;
    r[5] = dev()->DCFG;
    r[6] = G->GUSBCFG;
    r[7] = GPIOA->IDR & 0x1A00u;  // PA12 D+, PA11 D-, PA9 VBUS
}

// Resets the USB core and selects the on-chip full-speed PHY. False: the core reset hung.
//
// On the Nucleo about every second start hung here (CSRST never cleared, the core stayed a host and
// ignored every setting) although HSI48 was running. Resetting the block from the RCC first cures it:
// 1500 restarts without one hang (2026-12-19).
static bool core_reset() {
    RCC->AHB1RSTR |= RCC_AHB1RSTR_USB2OTGFSRST;
    (void)RCC->AHB1RSTR;
    delay_us(10);
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB2OTGFSRST;
    (void)RCC->AHB1RSTR;
    G->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    G->GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL;
    delay_us(20);  // ST: at least 10 PHY clocks between PHYSEL and the core reset
    const auto wait = [](uint32_t mask, uint32_t want) {
        const uint32_t t0 = tim5_now_us();
        while ((G->GRSTCTL & mask) != want) {
            if (tim5_now_us() - t0 > 2000u) return false;
        }
        return true;
    };
    if (!wait(USB_OTG_GRSTCTL_AHBIDL, USB_OTG_GRSTCTL_AHBIDL)) return false;
    G->GRSTCTL |= USB_OTG_GRSTCTL_CSRST;
    return wait(USB_OTG_GRSTCTL_CSRST, 0u);
}

void usb_init(uint8_t irq_priority) {
    // 48 MHz: HSI48, trimmed to the host's start-of-frame by the CRS.
    RCC->CR |= RCC_CR_HSI48ON;
    const uint32_t t0 = tim5_now_us();
    while (!(RCC->CR & RCC_CR_HSI48RDY) && tim5_now_us() - t0 < 1000u) {}
    RCC->D2CCIP2R |= RCC_D2CCIP2R_USBSEL;  // 3 = HSI48
    RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
    (void)RCC->APB1HENR;
    CRS->CFGR |= 3u << CRS_CFGR_SYNCSRC_Pos;  // USB2 start-of-frame; the reload value is right at reset
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;

    PWR->CR3 |= PWR_CR3_USB33DEN;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN;  // no external PHY
    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
    (void)RCC->AHB1ENR;
    pin_input(GPIOA, 9u, Pull::None);  // VBUS (rev A: through 22k / 33k)
    pin_af(GPIOA, 11u, 10u);
    pin_af(GPIOA, 12u, 10u);
    GPIOA->OSPEEDR |= (3u << 22) | (3u << 24);

    g_cdc.set_serial(reinterpret_cast<const uint32_t*>(UID_BASE));

    for (int tries = 0; tries < 10 && !core_reset(); ++tries) delay_ms(1);
    G->GCCFG = (G->GCCFG & ~USB_OTG_GCCFG_VBDEN) | USB_OTG_GCCFG_PWRDWN;  // PHY on
    G->GUSBCFG = (G->GUSBCFG & ~(USB_OTG_GUSBCFG_FHMOD | USB_OTG_GUSBCFG_TRDT)) |
                 USB_OTG_GUSBCFG_FDMOD | (6u << USB_OTG_GUSBCFG_TRDT_Pos);
    delay_ms(50);  // the switch to device mode takes 25 ms
    dev()->DCTL |= USB_OTG_DCTL_SDIS;  // stay off the bus until usb_poll() sees the cable
    G->GOTGCTL |= USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL;  // PA9 is watched as a plain input
    *reinterpret_cast<volatile uint32_t*>(kBase + USB_OTG_PCGCCTL_BASE) = 0u;
    dev()->DCFG |= USB_OTG_DCFG_DSPD;  // full speed, on-chip PHY

    G->GRXFSIZ = kRxWords;
    uint32_t at = kRxWords;
    G->DIEPTXF0_HNPTXFSIZ = (kEp0Words << 16) | at;
    at += kEp0Words;
    G->DIEPTXF[0] = (kDataWords << 16) | at;  // TX FIFO 1
    at += kDataWords;
    G->DIEPTXF[1] = (kNotifyWords << 16) | at;  // TX FIFO 2
    G->GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;
    for (uint32_t spins = 100000u; (G->GRSTCTL & USB_OTG_GRSTCTL_RXFFLSH) && spins; --spins) {}

    G->GINTSTS = 0xBFFFFFFFu;
    G->GINTMSK = USB_OTG_GINTMSK_USBRST | USB_OTG_GINTMSK_ENUMDNEM | USB_OTG_GINTMSK_RXFLVLM |
                 USB_OTG_GINTMSK_IEPINT | USB_OTG_GINTMSK_OEPINT;
    NVIC_SetPriority(OTG_FS_IRQn, irq_priority);
    NVIC_EnableIRQ(OTG_FS_IRQn);
    G->GAHBCFG |= USB_OTG_GAHBCFG_GINT;
}

bool usb_cable() { return (GPIOA->IDR & (1u << 9)) != 0u; }
bool usb_open() { return g_cdc.port_open(); }
uint32_t usb_dropped() { return g_dropped; }
uint32_t usb_resets() { return g_resets; }

const char* usb_state() {
    if (G->GINTSTS & USB_OTG_GINTSTS_CMOD) return "STUCK IN HOST MODE";
    if (g_cdc.port_open()) return "open";
    if (g_cdc.configured()) return "ready";
    if (g_cdc.address()) return "addressed";
    if (!usb_cable()) return "no 5V on the connector";
    return g_resets ? "bus reset" : "cable only";
}

void usb_poll() {
    const bool cable = usb_cable();
    if (cable == g_attached) return;
    g_attached = cable;
    irq_off();
    if (cable) {
        dev()->DCTL &= ~USB_OTG_DCTL_SDIS;
    } else {
        dev()->DCTL |= USB_OTG_DCTL_SDIS;
        g_cdc.reset();
        g_tx_busy = false;
    }
    NVIC_EnableIRQ(OTG_FS_IRQn);
}

void usb_write(const char* s) {
    irq_off();
    const bool open = g_cdc.port_open();
    const auto put = [open](char c) {
        if (g_head - g_tail >= kTx) {
            if (open) {
                ++g_dropped;
                return;
            }
            g_tail = g_tail + 1u;  // nobody listening: forget the oldest
        }
        g_tx[g_head % kTx] = c;
        g_head = g_head + 1u;
    };
    for (; *s; ++s) {
        if (*s == '\n') put('\r');
        put(*s);
    }
    pump();
    NVIC_EnableIRQ(OTG_FS_IRQn);
}

int usb_read() {
    if (g_rx_head == g_rx_tail) return -1;
    const int b = g_rx[g_rx_tail % kRx];
    g_rx_tail = g_rx_tail + 1u;
    return b;
}

}  // namespace board

extern "C" void OTG_FS_IRQHandler() {
    board::usb_isr();
    __DSB();
}
