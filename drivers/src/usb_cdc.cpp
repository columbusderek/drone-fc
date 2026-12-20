#include "drv/usb_cdc.hpp"

namespace drv {
namespace {

constexpr uint8_t lo(uint16_t v) { return static_cast<uint8_t>(v & 0xFFu); }
constexpr uint8_t hi(uint16_t v) { return static_cast<uint8_t>(v >> 8); }

constexpr uint8_t kDevice[18] = {
    18, 1, 0x00, 0x02,       // USB 2.0
    2, 2, 0,                 // communications device, abstract control model
    64,                      // endpoint 0 packet
    0x09, 0x12, 0x01, 0x00,  // 1209:0001
    0x00, 0x01,              // release 1.00
    1, 2, 3,                 // strings: maker, product, serial
    1};

constexpr uint16_t kConfigLen = 67;
constexpr uint8_t kConfig[kConfigLen] = {
    9, 2, lo(kConfigLen), hi(kConfigLen), 2, 1, 0, 0x80, 250,  // 2 interfaces, bus powered, 500 mA
    9, 4, 0, 0, 1, 2, 2, 1, 0,                                 // interface 0: control
    5, 0x24, 0x00, 0x10, 0x01,                                 // CDC header 1.10
    5, 0x24, 0x01, 0x00, 1,                                    // call management: none
    4, 0x24, 0x02, 0x02,                                       // line coding and line state
    5, 0x24, 0x06, 0, 1,                                       // interface 1 carries the data
    7, 5, 0x80 | UsbCdc::kEpNotify, 3, lo(UsbCdc::kNotifyPacket), 0, 16,
    9, 4, 1, 0, 2, 0x0A, 0, 0, 0,                              // interface 1: data
    7, 5, UsbCdc::kEpData, 2, lo(UsbCdc::kPacket), hi(UsbCdc::kPacket), 0,
    7, 5, 0x80 | UsbCdc::kEpData, 2, lo(UsbCdc::kPacket), hi(UsbCdc::kPacket), 0};

constexpr uint8_t kZeros[2] = {0, 0};
constexpr uint8_t kOne[1] = {1};
constexpr uint8_t kLanguages[4] = {4, 3, 0x09, 0x04};  // US English

}  // namespace

void UsbCdc::set_serial(const uint32_t uid[3]) {
    int n = 0;
    for (int w = 0; w < 3; ++w) {
        for (int i = 7; i >= 0; --i) {
            const uint32_t nib = (uid[w] >> (4 * i)) & 0xFu;
            serial_[n++] = static_cast<char>(nib < 10u ? '0' + nib : 'A' + nib - 10u);
        }
    }
    serial_[n] = '\0';
}

void UsbCdc::reset() {
    address_ = 0;
    cleared_ = 0;
    configured_ = dtr_ = false;
}

uint32_t UsbCdc::baud() const {
    return static_cast<uint32_t>(line_[0]) | (static_cast<uint32_t>(line_[1]) << 8) |
           (static_cast<uint32_t>(line_[2]) << 16) | (static_cast<uint32_t>(line_[3]) << 24);
}

uint8_t UsbCdc::take_cleared_halt() {
    const uint8_t ep = cleared_;
    cleared_ = 0;
    return ep;
}

UsbCdc::Reply UsbCdc::send(const uint8_t* d, size_t n, uint16_t asked) const {
    Reply r;
    r.kind = Reply::Kind::Send;
    r.data = d;
    r.len = n < asked ? static_cast<uint16_t>(n) : asked;
    r.zlp = r.len < asked && r.len % 64u == 0u;
    return r;
}

UsbCdc::Reply UsbCdc::string(uint8_t index, uint16_t asked) {
    const char* s = nullptr;
    switch (index) {
        case 0: return send(kLanguages, sizeof kLanguages, asked);
        case 1: s = "drone-fc"; break;
        case 2: s = "FC rev A bring-up"; break;
        case 3: s = serial_; break;
        default: return Reply{};
    }
    uint8_t n = 2;
    while (*s && n + 2u <= sizeof buf_) {
        buf_[n++] = static_cast<uint8_t>(*s++);
        buf_[n++] = 0;
    }
    buf_[0] = n;
    buf_[1] = 3;
    return send(buf_, n, asked);
}

UsbCdc::Reply UsbCdc::setup(const uint8_t s[8]) {
    const uint8_t type = s[0], req = s[1];
    const uint16_t value = static_cast<uint16_t>(s[2] | (s[3] << 8));
    const uint16_t index = static_cast<uint16_t>(s[4] | (s[5] << 8));
    const uint16_t len = static_cast<uint16_t>(s[6] | (s[7] << 8));
    Reply ack;
    ack.kind = Reply::Kind::Ack;

    if ((type & 0x60u) == 0x00u) {  // standard
        switch (req) {
            case 0:  // GET_STATUS: bus powered, nothing halted
                return (type & 0x80u) ? send(kZeros, 2, len) : Reply{};
            case 1:  // CLEAR_FEATURE
                if (type == 0x02u && value == 0u) {
                    cleared_ = lo(index);
                    return ack;
                }
                return Reply{};
            case 5:  // SET_ADDRESS
                address_ = static_cast<uint8_t>(value & 0x7Fu);
                return ack;
            case 6:  // GET_DESCRIPTOR
                switch (hi(value)) {
                    case 1: return send(kDevice, sizeof kDevice, len);
                    case 2: return send(kConfig, sizeof kConfig, len);
                    case 3: return string(lo(value), len);
                    default: return Reply{};  // full speed only: no device qualifier
                }
            case 8:  // GET_CONFIGURATION
                return send(configured_ ? kOne : kZeros, 1, len);
            case 9:  // SET_CONFIGURATION
                if (value > 1u) return Reply{};
                configured_ = value == 1u;
                dtr_ = false;
                return ack;
            case 10:  // GET_INTERFACE: only setting 0 exists
                return send(kZeros, 1, len);
            case 11:  // SET_INTERFACE
                return value == 0u ? ack : Reply{};
            default: return Reply{};
        }
    }
    if ((type & 0x7Fu) == 0x21u) {  // class request to an interface
        switch (req) {
            case 0x20: {  // SET_LINE_CODING
                if (len != sizeof line_) return Reply{};
                Reply r;
                r.kind = Reply::Kind::Receive;
                r.len = len;
                return r;
            }
            case 0x21: return send(line_, sizeof line_, len);
            case 0x22: dtr_ = (value & 1u) != 0u; return ack;  // SET_CONTROL_LINE_STATE
            case 0x23: return ack;                             // SEND_BREAK
            default: return Reply{};
        }
    }
    return Reply{};
}

void UsbCdc::data_out(const uint8_t* d, size_t n) {
    if (n != sizeof line_) return;
    for (size_t i = 0; i < n; ++i) line_[i] = d[i];
}

}  // namespace drv
