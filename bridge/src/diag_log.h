// =============================================================================
// Diagnostics without touching the serial port
// =============================================================================
// USB serial is the data channel, so nothing may print to it. diag::log()
// queues a line (from any task, never blocks); the link task drains the queue
// and sends each line to the host as a BRIDGE_LOG frame and to the on-screen
// log. ESP-IDF / Arduino / NimBLE / M5Unified logging is silenced at boot.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "jrs/protocol.h"

namespace diag {

constexpr size_t LINE_LEN = 96;  // "[Tag] message" incl. NUL

struct Line {
    uint32_t tMs;
    uint8_t level;  // jrs::LogLevel
    char text[LINE_LEN];
};

// Silence every logging path that could reach UART0. Call first thing in setup().
void silenceConsole();

void begin();

// printf-style. Safe from any task (not from ISRs). Drops the line if the queue is full.
void log(uint8_t level, const char* tag, const char* fmt, ...) __attribute__((format(printf, 3, 4)));

// Link task: fetch the next queued line.
bool pop(Line& out);

uint32_t droppedLines();

}  // namespace diag

#define DLOG_E(tag, ...) diag::log(jrs::LL_ERROR, tag, __VA_ARGS__)
#define DLOG_W(tag, ...) diag::log(jrs::LL_WARN, tag, __VA_ARGS__)
#define DLOG_I(tag, ...) diag::log(jrs::LL_INFO, tag, __VA_ARGS__)
#define DLOG_D(tag, ...) diag::log(jrs::LL_DEBUG, tag, __VA_ARGS__)
