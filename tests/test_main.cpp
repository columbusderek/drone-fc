#include "test.hpp"

int main(int argc, char** argv) {
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int run = 0, failed_cases = 0;
    for (t::Case* c = t::head(); c; c = c->next) {
        if (filter && std::strcmp(filter, c->group) != 0) continue;
        const int before = t::failures();
        std::printf("[ RUN  ] %s.%s\n", c->group, c->name);
        c->fn();
        const bool ok = t::failures() == before;
        std::printf("[ %s ] %s.%s\n", ok ? " OK " : "FAIL", c->group, c->name);
        ++run;
        if (!ok) ++failed_cases;
    }
    std::printf("%d tests, %d failed\n", run, failed_cases);
    if (run == 0) {
        std::printf("no tests matched '%s'\n", filter ? filter : "");
        return 1;
    }
    return failed_cases;
}
