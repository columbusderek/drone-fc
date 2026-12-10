// FlySky i-BUS receiver protocol (servo port of the FS-iA6B): 115200 8N1, a 32-byte frame
// about every 7 ms:
//   0x20 0x40 | 14 channels, uint16 little-endian, microseconds | checksum, uint16 LE
// checksum = 0xFFFF - (sum of the first 30 bytes).
//
// Feed it every received byte with its arrival time. A gap longer than kGapUs between bytes
// restarts the frame, so a lost byte costs one frame, not a permanent misalignment.
#pragma once

#include <cstdint>

#include "fc/rc.hpp"

namespace drv {

class IbusParser {
public:
    static constexpr int kFrameLen = 32;
    static constexpr int kChannels = 14;
    static constexpr uint32_t kGapUs = 3000;

    // Returns true when this byte completed a valid frame (then latest() holds it).
    bool feed(uint8_t byte, uint32_t t_us);

    const fc::RcFrame& latest() const { return frame_; }
    uint32_t frames() const { return frames_; }
    uint32_t checksum_errors() const { return bad_checksum_; }
    uint32_t sync_errors() const { return bad_header_; }

private:
    uint8_t buf_[kFrameLen] = {};
    int idx_ = 0;
    uint32_t last_byte_us_ = 0;
    bool have_last_ = false;
    fc::RcFrame frame_;
    uint32_t frames_ = 0;
    uint32_t bad_checksum_ = 0;
    uint32_t bad_header_ = 0;
};

}  // namespace drv
