#include "diag_log.h"

#include <Arduino.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/reent.h>

#include <atomic>

namespace diag {

namespace {

constexpr UBaseType_t QUEUE_DEPTH = 24;
QueueHandle_t s_queue = nullptr;
std::atomic<uint32_t> s_dropped{0};

int silentVprintf(const char*, va_list) { return 0; }

}  // namespace

void silenceConsole() {
    // ESP-IDF log (also used by precompiled Arduino libs, NimBLE's host port and M5Unified).
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_log_set_vprintf(&silentVprintf);
    // newlib printf/puts: send stdout/stderr to /dev/null for this task and,
    // via the global reent, for every task created afterwards (NimBLE host, link task).
    FILE* devnull = fopen("/dev/null", "w");
    if (devnull) {
        _GLOBAL_REENT->_stdout = devnull;
        _GLOBAL_REENT->_stderr = devnull;
        stdout = devnull;
        stderr = devnull;
    }
}

void begin() {
    if (!s_queue) {
        s_queue = xQueueCreate(QUEUE_DEPTH, sizeof(Line));
    }
}

void log(uint8_t level, const char* tag, const char* fmt, ...) {
    if (!s_queue) {
        return;
    }
    Line line;
    line.tMs = millis();
    line.level = level;
    int n = snprintf(line.text, sizeof(line.text), "[%s] ", tag ? tag : "Bridge");
    if (n < 0) {
        n = 0;
    }
    if ((size_t)n < sizeof(line.text)) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(line.text + n, sizeof(line.text) - (size_t)n, fmt, ap);
        va_end(ap);
    }
    if (xQueueSend(s_queue, &line, 0) != pdTRUE) {
        s_dropped.fetch_add(1, std::memory_order_relaxed);
    }
}

bool pop(Line& out) { return s_queue && xQueueReceive(s_queue, &out, 0) == pdTRUE; }

uint32_t droppedLines() { return s_dropped.load(std::memory_order_relaxed); }

}  // namespace diag
