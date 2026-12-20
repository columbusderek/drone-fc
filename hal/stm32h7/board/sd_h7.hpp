// microSD bring-up check on SDMMC1 (4-bit, PC8-PC12 + PD2, card detect PD15). Not the logger:
// single blocks, polled, 20 MHz. SDHC/SDXC cards only (over 2 GB).
#pragma once

#include <cstdint>

namespace board {

enum class SdStatus : uint8_t {
    Ok,
    NoCard,    // card detect is open
    NoAnswer,  // the card does not respond to commands
    OldCard,   // 2 GB or smaller: not supported
    BusWidth,  // answers, but 4-bit mode was refused
    ReadFail,
    WriteFail,
    Mismatch,  // what was read back is not what was written
    NotRestored,  // the test passed or failed, but putting the old contents back failed
};
const char* to_string(SdStatus s);

bool sd_card_in();
SdStatus sd_start();       // card set up, block 0 read; changes nothing on the card
uint32_t sd_size_mb();     // after Ok from sd_start()
uint32_t sd_last_error();  // SDMMC status flags of the last failure

// Writes one block near the end of the card, reads it back, compares, then puts the old contents
// back. Run it after sd_start() returned Ok.
SdStatus sd_write_test();

}  // namespace board
