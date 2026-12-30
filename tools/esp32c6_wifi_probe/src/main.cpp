#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <algorithm>
#include <vector>

#include "lwip/inet.h"
#include "lwip/ip_addr.h"
#include "ping/ping_sock.h"

#if __has_include("config.h")
#include "config.h"
#else
#include "config.example.h"
#warning "include/config.h not found, falling back to config.example.h"
#endif

#include "web_ui.h"

#ifndef FW_VERSION
#define FW_VERSION "1.0.0"
#endif

#ifndef MDNS_HOSTNAME
#define MDNS_HOSTNAME "wifi-probe"
#endif

#ifndef SAMPLE_INTERVAL_MS
#define SAMPLE_INTERVAL_MS 2000
#endif

#ifndef HISTORY_CAPACITY
#define HISTORY_CAPACITY 300
#endif

struct Sample {
  uint32_t uptimeSec;
  int8_t rssi;
  int16_t pingMs;
  uint8_t connected;
};

static WebServer server(80);
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static Sample g_history[HISTORY_CAPACITY];
static size_t g_histHead = 0;
static size_t g_histCount = 0;

static esp_ping_handle_t g_pingHandle = nullptr;
static bool g_pingActive = false;
static bool g_mdnsStarted = false;
static uint32_t g_reconnectCount = 0;
static bool g_hasConnectedOnce = false;
static unsigned long g_lastSampleMs = 0;
static unsigned long g_lastReconnectAttemptMs = 0;

// Ping stats protected by g_mux
static int32_t g_pingLastMs = -1;
static int32_t g_pingMinMs = -1;
static int32_t g_pingMaxMs = -1;
static uint64_t g_pingSumMs = 0;
static uint32_t g_pingSent = 0;
static uint32_t g_pingRecv = 0;
static uint32_t g_pingLost = 0;

static void onPingSuccess(esp_ping_handle_t hdl, void* args) {
  uint32_t elapsed = 0;
  esp_ping_get_profile(hdl, ESP_PING_PROF_TIMEGAP, &elapsed, sizeof(elapsed));
  portENTER_CRITICAL(&g_mux);
  g_pingLastMs = static_cast<int32_t>(elapsed);
  g_pingSent++;
  g_pingRecv++;
  g_pingSumMs += elapsed;
  if (g_pingMinMs < 0 || static_cast<int32_t>(elapsed) < g_pingMinMs) g_pingMinMs = elapsed;
  if (static_cast<int32_t>(elapsed) > g_pingMaxMs) g_pingMaxMs = elapsed;
  portEXIT_CRITICAL(&g_mux);
}

static void onPingTimeout(esp_ping_handle_t hdl, void* args) {
  (void)hdl;
  (void)args;
  portENTER_CRITICAL(&g_mux);
  g_pingLastMs = -1;
  g_pingSent++;
  g_pingLost++;
  portEXIT_CRITICAL(&g_mux);
}

static void stopGatewayPing() {
  if (g_pingHandle != nullptr) {
    esp_ping_stop(g_pingHandle);
    esp_ping_delete_session(g_pingHandle);
    g_pingHandle = nullptr;
  }
  g_pingActive = false;
}

static void startGatewayPing() {
  stopGatewayPing();

  IPAddress gw = WiFi.gatewayIP();
  if (gw == IPAddress(0, 0, 0, 0)) {
    return;
  }

  ip_addr_t target_addr;
  memset(&target_addr, 0, sizeof(target_addr));
  IP_ADDR4(&target_addr, gw[0], gw[1], gw[2], gw[3]);

  esp_ping_config_t config = ESP_PING_DEFAULT_CONFIG();
  config.target_addr = target_addr;
  config.count = ESP_PING_COUNT_INFINITE;
  config.interval_ms = SAMPLE_INTERVAL_MS;
  config.timeout_ms = 1000;

  esp_ping_callbacks_t cbs = {};
  cbs.on_ping_success = onPingSuccess;
  cbs.on_ping_timeout = onPingTimeout;

  if (esp_ping_new_session(&config, &cbs, &g_pingHandle) == ESP_OK) {
    if (esp_ping_start(g_pingHandle) == ESP_OK) {
      g_pingActive = true;
      Serial.printf("[PING] Started ICMP ping to gateway %s\n", gw.toString().c_str());
    } else {
      esp_ping_delete_session(g_pingHandle);
      g_pingHandle = nullptr;
    }
  }
}

static void onWiFiEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      Serial.println("========================================");
      Serial.printf("[WIFI] Connected to SSID: %s\n", WiFi.SSID().c_str());
      Serial.printf("[WIFI] STA MAC (for ARP bind): %s\n", WiFi.macAddress().c_str());
      Serial.printf("[WIFI] IP Address : %s\n", WiFi.localIP().toString().c_str());
      Serial.printf("[WIFI] Gateway    : %s\n", WiFi.gatewayIP().toString().c_str());
      Serial.printf("[WIFI] Subnet     : %s\n", WiFi.subnetMask().toString().c_str());
      Serial.printf("[WIFI] Channel    : %d | RSSI: %d dBm\n", WiFi.channel(), WiFi.RSSI());
      Serial.printf("[WIFI] Web UI     : http://%s/  or  http://%s.local/\n",
                    WiFi.localIP().toString().c_str(), MDNS_HOSTNAME);
      Serial.println("========================================");
      if (g_hasConnectedOnce) {
        g_reconnectCount++;
      }
      g_hasConnectedOnce = true;
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      Serial.println("[WIFI] Disconnected from AP");
      break;
    default:
      break;
  }
}

static int rssiToQuality(int rssi) {
  if (rssi <= -100) return 0;
  if (rssi >= -50) return 100;
  return 2 * (rssi + 100);
}

static String jsonEscape(const String& s) {
  String out;
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    switch (c) {
      case '\\': out += "\\\\"; break;
      case '"':  out += "\\\""; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<uint8_t>(c) < 0x20) {
          char buf[8];
          snprintf(buf, sizeof(buf), "\\u%04x", static_cast<uint8_t>(c));
          out += buf;
        } else {
          out += c;
        }
    }
  }
  return out;
}

static const char* authModeName(wifi_auth_mode_t mode) {
  switch (mode) {
    case WIFI_AUTH_OPEN:            return "OPEN";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-ENT";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3";
#ifdef WIFI_AUTH_WAPI_PSK
    case WIFI_AUTH_WAPI_PSK:        return "WAPI";
#endif
    default:                        return "OTHER";
  }
}

static void recordSample() {
  bool connected = (WiFi.status() == WL_CONNECTED);
  int8_t rssi = connected ? static_cast<int8_t>(WiFi.RSSI()) : 0;
  int16_t pingMs = -1;
  if (connected) {
    portENTER_CRITICAL(&g_mux);
    pingMs = static_cast<int16_t>(g_pingLastMs);
    portEXIT_CRITICAL(&g_mux);
  }

  Sample s;
  s.uptimeSec = millis() / 1000;
  s.rssi = rssi;
  s.pingMs = pingMs;
  s.connected = connected ? 1 : 0;

  g_history[g_histHead] = s;
  g_histHead = (g_histHead + 1) % HISTORY_CAPACITY;
  if (g_histCount < HISTORY_CAPACITY) g_histCount++;
}

static void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", WEB_UI_INDEX_HTML);
}

static void handleStatus() {
  bool connected = (WiFi.status() == WL_CONNECTED);
  int rssi = connected ? WiFi.RSSI() : 0;
  int32_t pLast, pMin, pMax;
  uint64_t pSum;
  uint32_t pSent, pRecv, pLost;

  portENTER_CRITICAL(&g_mux);
  pLast = g_pingLastMs;
  pMin = g_pingMinMs;
  pMax = g_pingMaxMs;
  pSum = g_pingSumMs;
  pSent = g_pingSent;
  pRecv = g_pingRecv;
  pLost = g_pingLost;
  portEXIT_CRITICAL(&g_mux);

  float pAvg = (pRecv > 0) ? (static_cast<float>(pSum) / pRecv) : 0.0f;
  float lossPct = (pSent > 0) ? (static_cast<float>(pLost) * 100.0f / pSent) : 0.0f;

  String json;
  json.reserve(512);
  json += "{";
  json += "\"chip\":\""; json += ESP.getChipModel(); json += "\",";
  json += "\"fw\":\""; json += FW_VERSION; json += "\",";
  json += "\"mac\":\""; json += WiFi.macAddress(); json += "\",";
  json += "\"ip\":\""; json += connected ? WiFi.localIP().toString() : String("0.0.0.0"); json += "\",";
  json += "\"gateway\":\""; json += connected ? WiFi.gatewayIP().toString() : String("0.0.0.0"); json += "\",";
  json += "\"subnet\":\""; json += connected ? WiFi.subnetMask().toString() : String("0.0.0.0"); json += "\",";
  json += "\"ssid\":\""; json += jsonEscape(connected ? WiFi.SSID() : String("")); json += "\",";
  json += "\"bssid\":\""; json += connected ? WiFi.BSSIDstr() : String(""); json += "\",";
  json += "\"channel\":"; json += connected ? WiFi.channel() : 0; json += ",";
  json += "\"rssi\":"; json += rssi; json += ",";
  json += "\"quality\":"; json += connected ? rssiToQuality(rssi) : 0; json += ",";
  json += "\"connected\":"; json += connected ? "true" : "false"; json += ",";
  json += "\"uptime_s\":"; json += (millis() / 1000); json += ",";
  json += "\"reconnects\":"; json += g_reconnectCount; json += ",";
  json += "\"ping_last\":"; json += pLast; json += ",";
  json += "\"ping_min\":"; json += pMin; json += ",";
  json += "\"ping_max\":"; json += pMax; json += ",";
  json += "\"ping_avg\":"; json += String(pAvg, 1); json += ",";
  json += "\"ping_sent\":"; json += pSent; json += ",";
  json += "\"ping_recv\":"; json += pRecv; json += ",";
  json += "\"ping_lost\":"; json += pLost; json += ",";
  json += "\"loss_pct\":"; json += String(lossPct, 2); json += ",";
  json += "\"mdns\":\""; json += g_mdnsStarted ? MDNS_HOSTNAME : ""; json += "\",";
  json += "\"free_heap\":"; json += ESP.getFreeHeap();
  json += "}";

  server.send(200, "application/json; charset=utf-8", json);
}

static void handleHistory() {
  String json;
  json.reserve(g_histCount * 22 + 8);
  json += "[";
  size_t start = (g_histCount < HISTORY_CAPACITY) ? 0 : g_histHead;
  for (size_t i = 0; i < g_histCount; i++) {
    const Sample& s = g_history[(start + i) % HISTORY_CAPACITY];
    if (i > 0) json += ",";
    json += "[";
    json += s.uptimeSec; json += ",";
    json += static_cast<int>(s.rssi); json += ",";
    json += static_cast<int>(s.pingMs); json += ",";
    json += static_cast<int>(s.connected);
    json += "]";
  }
  json += "]";
  server.send(200, "application/json; charset=utf-8", json);
}

static void handleExportCsv() {
  String csv;
  csv.reserve(g_histCount * 24 + 48);
  csv += "uptime_s,rssi_dbm,ping_ms,connected\n";
  size_t start = (g_histCount < HISTORY_CAPACITY) ? 0 : g_histHead;
  for (size_t i = 0; i < g_histCount; i++) {
    const Sample& s = g_history[(start + i) % HISTORY_CAPACITY];
    csv += s.uptimeSec; csv += ",";
    csv += static_cast<int>(s.rssi); csv += ",";
    csv += static_cast<int>(s.pingMs); csv += ",";
    csv += static_cast<int>(s.connected); csv += "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=\"wifi_probe_history.csv\"");
  server.send(200, "text/csv; charset=utf-8", csv);
}

static void handleScan() {
  int n = WiFi.scanNetworks(false, true);
  struct ApInfo {
    String ssid;
    String bssid;
    int32_t ch;
    int32_t rssi;
    const char* enc;
  };

  std::vector<ApInfo> list;
  if (n > 0) {
    list.reserve(n);
    for (int i = 0; i < n; i++) {
      ApInfo ap;
      ap.ssid = WiFi.SSID(i);
      ap.bssid = WiFi.BSSIDstr(i);
      ap.ch = WiFi.channel(i);
      ap.rssi = WiFi.RSSI(i);
      ap.enc = authModeName(WiFi.encryptionType(i));
      list.push_back(ap);
    }
    std::sort(list.begin(), list.end(), [](const ApInfo& a, const ApInfo& b) {
      return a.rssi > b.rssi;
    });
  }
  WiFi.scanDelete();

  String json;
  json.reserve(list.size() * 96 + 8);
  json += "[";
  for (size_t i = 0; i < list.size(); i++) {
    if (i > 0) json += ",";
    json += "{\"ssid\":\""; json += jsonEscape(list[i].ssid);
    json += "\",\"bssid\":\""; json += list[i].bssid;
    json += "\",\"ch\":"; json += list[i].ch;
    json += ",\"rssi\":"; json += list[i].rssi;
    json += ",\"enc\":\""; json += list[i].enc;
    json += "\"}";
  }
  json += "]";
  server.send(200, "application/json; charset=utf-8", json);
}

static void handleOtaPage() {
  server.send_P(200, "text/html; charset=utf-8", WEB_UI_OTA_HTML);
}

static void handleOtaUpload() {
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("[OTA] Start: %s\n", upload.filename.c_str());
    stopGatewayPing();
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      Serial.printf("[OTA] Success: %u bytes\n", upload.totalSize);
    } else {
      Update.printError(Serial);
    }
  }
}

static void handleOtaDone() {
  if (Update.hasError()) {
    server.send(500, "text/plain; charset=utf-8", Update.errorString());
  } else {
    server.send(200, "text/plain; charset=utf-8", "OK");
    delay(500);
    ESP.restart();
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  Serial.println();
  Serial.printf("[BOOT] ESP32-C6 Wi-Fi Probe v%s\n", FW_VERSION);
  Serial.printf("[BOOT] Chip: %s (rev %d)\n", ESP.getChipModel(), ESP.getChipRevision());

  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.setHostname(MDNS_HOSTNAME);

  Serial.printf("[BOOT] STA MAC Address: %s\n", WiFi.macAddress().c_str());
  Serial.printf("[BOOT] Connecting to SSID: %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/history", HTTP_GET, handleHistory);
  server.on("/api/export.csv", HTTP_GET, handleExportCsv);
  server.on("/api/scan", HTTP_GET, handleScan);
  server.on("/update", HTTP_GET, handleOtaPage);
  server.on("/update", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.onNotFound([]() {
    server.send(404, "text/plain; charset=utf-8", "Not Found");
  });
  server.begin();
  Serial.println("[HTTP] Server started on port 80");
}

void loop() {
  server.handleClient();

  unsigned long now = millis();
  bool connected = (WiFi.status() == WL_CONNECTED);

  if (connected) {
    if (!g_mdnsStarted) {
      if (MDNS.begin(MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
        g_mdnsStarted = true;
        Serial.printf("[MDNS] Started: http://%s.local/\n", MDNS_HOSTNAME);
      }
    }
    if (!g_pingActive) {
      startGatewayPing();
    }
  } else {
    if (g_pingActive) {
      stopGatewayPing();
    }
    if (now - g_lastReconnectAttemptMs >= 10000) {
      g_lastReconnectAttemptMs = now;
      Serial.println("[WIFI] Reconnecting...");
      WiFi.reconnect();
    }
  }

  if (now - g_lastSampleMs >= SAMPLE_INTERVAL_MS) {
    g_lastSampleMs = now;
    recordSample();
  }
}
