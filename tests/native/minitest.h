// Minimal header-only test framework for host-native C++ tests.
//
//   #include "minitest.h"
//   TEST(cobs_roundtrip) { CHECK(x == 1); CHECK_EQ(a, b); }
//
// Each *_test.cpp file is compiled into its own executable by
// tests/native/CMakeLists.txt; MINITEST_MAIN is defined there so every test
// binary gets a main() that runs all registered tests.
#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace minitest {

struct Case {
    const char* name;
    std::function<void()> fn;
};

inline std::vector<Case>& registry() {
    static std::vector<Case> r;
    return r;
}

inline int& failures() {
    static int f = 0;
    return f;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

inline void fail(const char* file, int line, const std::string& what) {
    std::printf("    FAIL %s:%d: %s\n", file, line, what.c_str());
    failures()++;
}

inline int runAll() {
    int failedCases = 0;
    for (auto& c : registry()) {
        int before = failures();
        c.fn();
        bool ok = failures() == before;
        std::printf("[%s] %s\n", ok ? " OK " : "FAIL", c.name);
        if (!ok) {
            failedCases++;
        }
    }
    std::printf("%zu tests, %d failed\n", registry().size(), failedCases);
    return failedCases == 0 ? 0 : 1;
}

}  // namespace minitest

#define MT_CONCAT2(a, b) a##b
#define MT_CONCAT(a, b) MT_CONCAT2(a, b)

#define TEST(name)                                                        \
    static void name();                                                   \
    static minitest::Registrar MT_CONCAT(_mt_reg_, name)(#name, &name);   \
    static void name()

#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) minitest::fail(__FILE__, __LINE__, "CHECK(" #cond ")"); \
    } while (0)

#define CHECK_EQ(a, b)                                                                    \
    do {                                                                                  \
        auto _va = (a);                                                                   \
        auto _vb = (b);                                                                   \
        if (!(_va == _vb))                                                                \
            minitest::fail(__FILE__, __LINE__,                                            \
                           std::string("CHECK_EQ(" #a ", " #b ") got ") +                 \
                               std::to_string((long long)_va) + " vs " +                  \
                               std::to_string((long long)_vb));                           \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                             \
    do {                                                                                  \
        double _va = (double)(a);                                                         \
        double _vb = (double)(b);                                                         \
        if (std::fabs(_va - _vb) > (tol))                                                 \
            minitest::fail(__FILE__, __LINE__,                                            \
                           std::string("CHECK_NEAR(" #a ", " #b ") got ") +               \
                               std::to_string(_va) + " vs " + std::to_string(_vb));       \
    } while (0)

#ifdef MINITEST_MAIN
int main() { return minitest::runAll(); }
#endif
