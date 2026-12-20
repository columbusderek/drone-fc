// USB serial port on PA11/PA12 (USB2_OTG_FS, full speed, no DMA). Shows up on the PC as a COM
// port by Windows' own driver. Any baud rate works.
//
// Output goes through a 16 KB buffer sent by the USB interrupt, so writing never waits. While no
// program has the port open the newest 16 KB are kept, so opening it late still shows the boot
// messages. The program must raise DTR (most terminals do).
//
// Clock: HSI48, trimmed by the host's 1 ms frames, so USB works even if the crystal does not.
#pragma once

#include <cstddef>
#include <cstdint>

namespace board {

void usb_init(uint8_t irq_priority);  // needs TIM5 running; ~60 ms
void usb_poll();                      // background, often: attaches and detaches with the cable
void usb_write(const char* s);        // background only; '\n' goes out as CR LF
int usb_read();                       // next byte from the PC, or -1
bool usb_cable();                     // 5 V present on the USB connector (PA9)
bool usb_open();                      // a program on the PC has the port open
bool usb_wires();                     // before usb_init(): a PC holds both data wires low
void usb_regs(uint32_t (&r)[8]);      // peripheral state, for fault finding
const char* usb_state();              // how far the connection has got, in words
uint32_t usb_resets();                // bus resets seen: 0 with a cable in means no PC answers
uint32_t usb_dropped();               // bytes lost because the buffer was full while open

}  // namespace board
