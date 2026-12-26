#pragma once

#include <Arduino.h>
#include "config.h"

struct IspResult {
    bool ok = false;
    String message;
    size_t bytesFlashed = 0;
};

using IspProgressCb = void (*)(int pct, const String& msg);

// Strictly checks safety interlock before flashing:
// BREW == 0 && P < 0.5 Bar && RPM == 0
bool stm32IspCheckSafety(const TelemetryFrame& tf, String& errOut);

// Downloads firmware .bin from url to LittleFS and flashes STM32 via AN3155 (115200 8E1).
// Caller must pause normal UART1 telemetry polling around this call.
IspResult stm32IspFlashFromUrl(const String& url, const TelemetryFrame& tf, IspProgressCb progressCb = nullptr);

// Flashes STM32 directly from a pre-staged LittleFS binary (e.g. received over ESP-NOW).
// Removes the staged file upon completion if removeAfter is true.
IspResult stm32IspFlashFromFile(const char* path, size_t expectedSize, const TelemetryFrame& tf,
                                IspProgressCb progressCb = nullptr, bool removeAfter = true);
