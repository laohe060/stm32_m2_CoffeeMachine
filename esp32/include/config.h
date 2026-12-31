#pragma once

#include <Arduino.h>

#ifdef BOARD_XIAO_ESP32C6
// ============================================================================
// Hardware Pin Definitions (Seeed Studio XIAO ESP32C6)
// Left edge D0..D3 (all clean 3.3V GPIOs, no strapping/ROM-UART0 conflicts):
//   D0=GPIO0 (BOOT0), D1=GPIO1 (NRST), D2=GPIO2 (TX->PA10), D3=GPIO21 (RX->PA9)
// Onboard RF antenna switch (internal):
//   GPIO3  = RF switch power enable (LOW = ON)
//   GPIO14 = RF antenna select (LOW = onboard ceramic, HIGH = external U.FL)
// ============================================================================
constexpr int PIN_STM32_BOOT0 = 0;   // D0 (GPIO0)  -> STM32 BOOT0
constexpr int PIN_STM32_NRST  = 1;   // D1 (GPIO1)  -> STM32 NRST (idle INPUT high-Z, pulse LOW 80 ms)
constexpr int PIN_UART1_TX    = 2;   // D2 (GPIO2)  -> STM32 PA10 (USART1_RX)
constexpr int PIN_UART1_RX    = 21;  // D3 (GPIO21) -> STM32 PA9  (USART1_TX)
constexpr int PIN_RF_SW_EN    = 3;   // Onboard RF switch power (LOW = enable)
constexpr int PIN_RF_SW_ANT   = 14;  // Onboard RF antenna select (LOW = ceramic, HIGH = external U.FL)

constexpr const char* BOARD_TAG            = "xiao-esp32c6";
constexpr const char* DEFAULT_TX_POWER_STR = "15";
constexpr const char* AP_FALLBACK_SSID     = "Espresso-C6-Setup";
constexpr const char* AP_FALLBACK_PASS     = "espressoc6";
#else
// ============================================================================
// Hardware Pin Definitions (ESP32-C3 SuperMini)
// STRICTLY FORBIDDEN to initialize GPIO 0, 1, 2, 8, 9, 20, 21
// ============================================================================
constexpr int PIN_STM32_BOOT0 = 4;  // GPIO4 -> STM32 BOOT0
constexpr int PIN_STM32_NRST  = 5;  // GPIO5 -> STM32 NRST (idle INPUT high-Z, pulse LOW 80 ms)
constexpr int PIN_UART1_TX    = 6;  // GPIO6 -> STM32 PA10 (USART1_RX)
constexpr int PIN_UART1_RX    = 7;  // GPIO7 -> STM32 PA9  (USART1_TX)

constexpr const char* BOARD_TAG            = "esp32-c3-supermini";
constexpr const char* DEFAULT_TX_POWER_STR = "8.5";
constexpr const char* AP_FALLBACK_SSID     = "Espresso-C3-Setup";
constexpr const char* AP_FALLBACK_PASS     = "espressoc3";
#endif

// ============================================================================
// Network & Timing Constants
// ============================================================================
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
