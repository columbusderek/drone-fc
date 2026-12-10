// Register access to one device on a bus (an I2C address, or an SPI chip select).
// Board code implements it; tests use a fake. Blocking: for init and slow reads only, not for
// the 2 kHz path (the board reads that asynchronously and hands the bytes to the decoders).
#pragma once

#include <cstddef>
#include <cstdint>

namespace drv {

class RegBus {
public:
    virtual ~RegBus() = default;
    virtual bool read(uint8_t reg, uint8_t* buf, size_t len) = 0;
    virtual bool write(uint8_t reg, uint8_t value) = 0;
};

using DelayMsFn = void (*)(uint32_t ms);

}  // namespace drv
