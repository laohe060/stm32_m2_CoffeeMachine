#pragma once

#include <Arduino.h>

// ============================================================================
// Hardware Pin Definitions (ESP32-C3 SuperMini)
// STRICTLY FORBIDDEN to initialize GPIO 0, 1, 2, 8, 9, 20, 21
// ============================================================================
constexpr int PIN_STM32_BOOT0 = 4;  // GPIO4 -> STM32 BOOT0
constexpr int PIN_STM32_NRST  = 5;  // GPIO5 -> STM32 NRST (idle INPUT high-Z, pulse LOW 80 ms)
constexpr int PIN_UART1_TX    = 6;  // GPIO6 -> STM32 PA10 (USART1_RX)
constexpr int PIN_UART1_RX    = 7;  // GPIO7 -> STM32 PA9  (USART1_TX)

// ============================================================================
// Network & Timing Constants
// ============================================================================
constexpr const char* AP_FALLBACK_SSID = "Espresso-C3-Setup";
constexpr const char* AP_FALLBACK_PASS = "espressoc3";
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 12000;
constexpr uint32_t ROLLBACK_CONFIRM_DELAY_MS = 10000;
constexpr uint32_t SIM_INTERVAL_MS = 40;  // 25 Hz (2 ticks of 20 ms)

constexpr int MAX_PROFILES = 10;
constexpr int MAX_RECIPE_STEPS = 15;
constexpr const char* PROFILES_PATH = "/profiles.json";
constexpr const char* HIST_INDEX_PATH = "/hist_index.json";
constexpr int HIST_MAX_PER_CAT = 10;
constexpr size_t HIST_MIN_FREE_BYTES = 184320;  // Reserve 180 KB for /stm32_fw.bin & /shot_active.csv

// ============================================================================
// Telemetry State (20 Hz frame from STM32 or Simulator)
// ============================================================================
struct TelemetryFrame {
    uint32_t brewMs      = 0;
    float    press       = 0.0f;
    float    targetFlow  = 0.0f;
    float    rpm         = 0.0f;
    float    targetRpm   = 0.0f;
    float    volt        = 0.0f;
    float    voltAct     = 0.0f;
    int      isBrewing   = 0;
    int      step        = 0;
    int      trip        = 0;
    int      arbMode     = 0;  // 0=FLOW, 1=PRESS_OPV
    float    targetPress = 8.8f;
    float    estFlow     = 0.0f;
    uint32_t lastRxMs    = 0;
};
