// Minimal test harness: TEST(group, name) { CHECK(...); CHECK_NEAR(a, b, tol); }
// Run: fc_tests [group-filter]. Exit code = number of failed tests.
#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>

namespace t {

struct Case {
    const char* group;
    const char* name;
    void (*fn)();
    Case* next;
};

inline Case*& head() {
    static Case* h = nullptr;
    return h;
}
inline int& failures() {
    static int f = 0;
    return f;
}

struct Register {
    Case c;
    Register(const char* g, const char* n, void (*fn)()) : c{g, n, fn, nullptr} {
        Case** p = &head();
        while (*p) p = &(*p)->next;  // keep file order
        *p = &c;
    }
};

inline void fail(const char* file, int line, const char* msg) {
    std::printf("    FAIL %s:%d: %s\n", file, line, msg);
    ++failures();
}

}  // namespace t

#define TEST(group, name)                                                    \
    static void test_##group##_##name();                                     \
    static t::Register reg_##group##_##name(#group, #name, &test_##group##_##name); \
    static void test_##group##_##name()

#define CHECK(cond)                                    \
    do {                                               \
        if (!(cond)) t::fail(__FILE__, __LINE__, #cond); \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                  \
    do {                                                                                       \
        const double a_ = static_cast<double>(a), b_ = static_cast<double>(b);                 \
        if (!(std::fabs(a_ - b_) <= static_cast<double>(tol))) {                               \
            char buf_[256];                                                                    \
            std::snprintf(buf_, sizeof buf_, "%s = %.6g, %s = %.6g, tol %.3g", #a, a_, #b, b_, \
                          static_cast<double>(tol));                                           \
            t::fail(__FILE__, __LINE__, buf_);                                                 \
        }                                                                                      \
    } while (0)

// Print a measured value next to the test (shows up in the ctest log).
#define NOTE(...)                \
    do {                         \
        std::printf("    note: "); \
        std::printf(__VA_ARGS__); \
        std::printf("\n");       \
    } while (0)
