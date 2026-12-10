// Fixed-size text builder for log lines on the board: no heap, no printf (newlib's printf
// family can pull in malloc, which the bare-metal build refuses to link).
//
//   fc::Text<96> t;
//   t.str("jitter ").fixed(1234, 3).str(" us");   // "jitter 1.234 us"
//
// Anything that does not fit is dropped and truncated() turns true; the buffer always stays
// NUL-terminated.
#pragma once

#include <cstddef>
#include <cstdint>

namespace fc {

template <size_t N>
class Text {
    static_assert(N >= 2, "Text needs room for one character and the terminator");

public:
    Text() { buf_[0] = '\0'; }

    Text& ch(char c) {
        if (len_ + 1 < N) {
            buf_[len_++] = c;
            buf_[len_] = '\0';
        } else {
            truncated_ = true;
        }
        return *this;
    }
    Text& str(const char* s) {
        while (*s) ch(*s++);
        return *this;
    }
    Text& u32(uint32_t v) {
        char d[10];
        int n = 0;
        do {
            d[n++] = static_cast<char>('0' + v % 10u);
            v /= 10u;
        } while (v);
        while (n) ch(d[--n]);
        return *this;
    }
    // Upper-case hex with exactly `digits` digits (no prefix): hex(0x2003, 4) = "2003".
    Text& hex(uint32_t v, int digits = 8) {
        for (int i = digits - 1; i >= 0; --i) {
            const uint32_t nib = (v >> (4 * i)) & 0xFu;
            ch(static_cast<char>(nib < 10u ? '0' + nib : 'A' + nib - 10u));
        }
        return *this;
    }
    Text& i32(int32_t v) {
        if (v < 0) {
            ch('-');
            return u32(0u - static_cast<uint32_t>(v));
        }
        return u32(static_cast<uint32_t>(v));
    }
    // value / 10^decimals with exactly `decimals` digits after the point: fixed(1234, 3) = "1.234".
    Text& fixed(int32_t value, int decimals) {
        uint32_t scale = 1;
        for (int i = 0; i < decimals; ++i) scale *= 10u;
        uint32_t mag = value < 0 ? 0u - static_cast<uint32_t>(value) : static_cast<uint32_t>(value);
        if (value < 0) ch('-');
        u32(mag / scale);
        if (decimals > 0) {
            ch('.');
            uint32_t frac = mag % scale;
            for (uint32_t div = scale / 10u; div; div /= 10u) {
                ch(static_cast<char>('0' + (frac / div) % 10u));
            }
        }
        return *this;
    }
    Text& clear() {
        len_ = 0;
        buf_[0] = '\0';
        truncated_ = false;
        return *this;
    }

    const char* c_str() const { return buf_; }
    size_t size() const { return len_; }
    bool truncated() const { return truncated_; }

private:
    char buf_[N];
    size_t len_ = 0;
    bool truncated_ = false;
};

}  // namespace fc
