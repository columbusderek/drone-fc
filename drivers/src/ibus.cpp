#include "drv/ibus.hpp"

namespace drv {

bool IbusParser::feed(uint8_t byte, uint32_t t_us) {
    if (have_last_ && t_us - last_byte_us_ > kGapUs) idx_ = 0;
    last_byte_us_ = t_us;
    have_last_ = true;

    if (idx_ == 0 && byte != 0x20) {
        ++bad_header_;
        return false;
    }
    if (idx_ == 1 && byte != 0x40) {
        ++bad_header_;
        idx_ = 0;
        return false;
    }
    buf_[idx_++] = byte;
    if (idx_ < kFrameLen) return false;
    idx_ = 0;

    uint16_t sum = 0xFFFF;
    for (int i = 0; i < kFrameLen - 2; ++i) sum = static_cast<uint16_t>(sum - buf_[i]);
    const uint16_t rx = static_cast<uint16_t>(buf_[30] | (buf_[31] << 8));
    if (sum != rx) {
        ++bad_checksum_;
        return false;
    }
    for (int c = 0; c < kChannels; ++c) {
        // The top nibble of each channel word carries sensor data on some receivers.
        frame_.ch[c] = static_cast<uint16_t>((buf_[2 + 2 * c] | (buf_[3 + 2 * c] << 8)) & 0x0FFF);
    }
    frame_.count = kChannels;
    frame_.t_us = t_us;
    ++frames_;
    return true;
}

}  // namespace drv
