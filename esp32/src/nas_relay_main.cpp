#include <Arduino.h>
#include <ElegantOTA.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_now.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>

#include "espnow_link_proto.h"

// ============================================================================
// Stage 2 Production Firmware — Stamp ESP32-C3 Standalone Wi-Fi <-> ESP-NOW Relay
// Powered permanently by a 5V USB wall charger (no NAS USB cable).
//   - Connects to home 2.4G Wi-Fi (auto follows router channel, TX = 19.5 dBm)
//   - Transparently forwards framed ESP-NOW packets <-> Armbian NAS UDP :8095
//   - Broadcasts discovery beacon JSON every 3s to UDP :8096
//   - Serves permanent WebServer(80) setup page + ElegantOTA (/update)
//   - Zero GPIOs used; btStop() enabled.
// ============================================================================

#ifndef FW_VERSION
#define FW_VERSION "relay-2.0.0"
#endif

namespace {

constexpr uint8_t  ROLE_NAS_RELAY     = 2;
constexpr uint16_t UDP_BRIDGE_PORT    = 8095;
constexpr uint16_t UDP_BEACON_PORT    = 8096;
constexpr uint32_t BEACON_INTERVAL_MS = 3000;
constexpr uint32_t WIFI_RECONNECT_MS  = 15000;

Preferences g_prefs;
WebServer   g_http(80);
WiFiUDP     g_udp;

uint8_t     g_selfMac[6]   = {0};
uint8_t     g_peerMac[6]   = {0};
bool        g_paired       = false;

String      g_wifiSsid;
String      g_wifiPass;
bool        g_wifiOnline   = false;
bool        g_apFallback   = false;
uint32_t    g_lastWifiTry  = 0;
uint32_t    g_lastBeaconMs = 0;

uint8_t     g_channel      = ESPNOW_DEFAULT_CHANNEL;
uint8_t     g_txQdbm       = ESPNOW_RELAY_DEFAULT_TX_QDBM; // 19.5 dBm default
uint16_t    g_txSeq        = 0;
bool        g_otaConfirmed = false;

// Track active Armbian NAS gateway endpoint
IPAddress   g_nasIp;
uint16_t    g_nasPort      = 0;
uint32_t    g_lastNasRxMs  = 0;

// Forwarding queue (ESP-NOW RX callback -> main loop UDP TX)
struct UdpFwdItem {
    uint16_t len;
    uint8_t  data[250];
};
constexpr size_t FWD_Q_CAP = 16;
volatile size_t  g_fwdHead = 0;
volatile size_t  g_fwdTail = 0;
UdpFwdItem       g_fwdQ[FWD_Q_CAP];

// Stats
volatile uint32_t g_statEspNowRx   = 0;
volatile uint32_t g_statEspNowTx   = 0;
volatile uint32_t g_statUdpRx      = 0;
volatile uint32_t g_statUdpTx      = 0;
volatile uint32_t g_statLastPeerMs = 0;
volatile int8_t   g_statPeerRssi   = -127;

volatile bool g_gotPairReq         = false;
uint8_t       g_pairReqMac[6]      = {0};

String        g_cliLine;

void loadConfig() {
    g_prefs.begin("relay_cfg", true);
    if (g_prefs.getBytesLength("peer") == 6) {
        g_prefs.getBytes("peer", g_peerMac, 6);
        g_paired = espnow_mac_valid(g_peerMac);
    }
    g_txQdbm = g_prefs.getUChar("tx", ESPNOW_RELAY_DEFAULT_TX_QDBM);
    g_prefs.end();

    // Reuse Wi-Fi credentials from Stage 1 relay namespace if already configured!
    g_prefs.begin("relay_wifi", true);
    g_wifiSsid = g_prefs.getString("ssid", "");
    g_wifiPass = g_prefs.getString("pass", "");
    g_prefs.end();

    if (g_wifiSsid.length() == 0) {
        g_prefs.begin("espresso", true);
        g_wifiSsid = g_prefs.getString("ssid", "");
        g_wifiPass = g_prefs.getString("pass", "");
        g_prefs.end();
    }
}

void savePeerConfig() {
    g_prefs.begin("relay_cfg", false);
    if (g_paired) {
        g_prefs.putBytes("peer", g_peerMac, 6);
    } else {
        g_prefs.remove("peer");
    }
    g_prefs.putUChar("tx", g_txQdbm);
    g_prefs.end();
}

void saveWifiCredentials(const String& ssid, const String& pass) {
    g_wifiSsid = ssid;
    g_wifiPass = pass;
    g_prefs.begin("relay_wifi", false);
    g_prefs.putString("ssid", g_wifiSsid);
    g_prefs.putString("pass", g_wifiPass);
    g_prefs.end();
}

void enqueueToNas(const uint8_t* data, int len) {
    if (len <= 0 || len > 250) return;
    size_t nextHead = (g_fwdHead + 1) % FWD_Q_CAP;
    if (nextHead == g_fwdTail) return; // Drop oldest pressure guard
    g_fwdQ[g_fwdHead].len = static_cast<uint16_t>(len);
    memcpy(g_fwdQ[g_fwdHead].data, data, static_cast<size_t>(len));
    g_fwdHead = nextHead;
}

void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    EspNowFrameHeader hdr;
    const uint8_t* payload = nullptr;
    if (!espnow_parse_frame(data, static_cast<size_t>(len), hdr, payload)) {
        return;
    }

    const int8_t rssi = espnow_rssi_tracker().lastRssi;
    g_statEspNowRx    = g_statEspNowRx + 1;
    g_statLastPeerMs  = millis();
    if (rssi > -120 && rssi < 0) {
        g_statPeerRssi = rssi;
    }

    if (hdr.type == MSG_PAIR_REQ && hdr.len == sizeof(PairPayload)) {
        memcpy(g_pairReqMac, mac, 6);
        g_gotPairReq = true;
        return;
    }

    // Forward all production frames transparently to Armbian NAS
    enqueueToNas(data, len);
}

void replyPairAck(const uint8_t targetMac[6]) {
    memcpy(g_peerMac, targetMac, 6);
    g_paired = true;
    espnow_ensure_peer(g_peerMac);
    savePeerConfig();

    PairPayload pp;
    pp.role    = ROLE_NAS_RELAY;
    pp.channel = g_wifiOnline ? static_cast<uint8_t>(WiFi.channel()) : g_channel;
    pp.lr_mode = 0;
    pp.tx_qdbm = g_txQdbm;
    memcpy(pp.mac, g_selfMac, 6);

    uint8_t buf[64];
    size_t n = espnow_build_frame(buf, sizeof(buf), MSG_PAIR_ACK, ++g_txSeq, &pp, sizeof(pp));
    if (n > 0) {
        for (int i = 0; i < 3; ++i) {
            esp_now_send(g_peerMac, buf, n);
            delay(15);
        }
        g_statEspNowTx += 3;
    }
}

String buildStatusJson() {
    char selfStr[18], peerStr[18];
    espnow_mac_to_str(g_selfMac, selfStr);
    espnow_mac_to_str(g_peerMac, peerStr);
    String ipStr = g_wifiOnline ? WiFi.localIP().toString() : (g_apFallback ? WiFi.softAPIP().toString() : "0.0.0.0");
    int wifiRssi = g_wifiOnline ? WiFi.RSSI() : -127;
    uint8_t activeCh = g_wifiOnline ? static_cast<uint8_t>(WiFi.channel()) : g_channel;
    uint32_t peerAgeMs = g_statLastPeerMs > 0 ? (millis() - g_statLastPeerMs) : 999999u;

    char buf[384];
    snprintf(buf, sizeof(buf),
             "{\"role\":\"nas_relay\",\"ver\":\"%s\",\"mac\":\"%s\",\"paired\":%u,\"peer\":\"%s\","
             "\"ch\":%u,\"tx_dbm\":%.2f,\"wifi\":%u,\"ip\":\"%s\",\"wifi_rssi\":%d,\"ssid\":\"%s\","
             "\"peer_rssi\":%d,\"peer_age_ms\":%lu,\"rx\":%lu,\"tx\":%lu,\"udp_rx\":%lu,\"udp_tx\":%lu}",
             FW_VERSION, selfStr, g_paired ? 1 : 0, peerStr,
             activeCh, g_txQdbm / 4.0f, g_wifiOnline ? 1 : 0, ipStr.c_str(), wifiRssi, g_wifiSsid.c_str(),
             static_cast<int>(g_statPeerRssi), static_cast<unsigned long>(peerAgeMs),
             static_cast<unsigned long>(g_statEspNowRx), static_cast<unsigned long>(g_statEspNowTx),
             static_cast<unsigned long>(g_statUdpRx), static_cast<unsigned long>(g_statUdpTx));
    return String(buf);
}

void sendBeaconToNas() {
    if (!g_wifiOnline) return;
    String json = buildStatusJson();
    IPAddress bcast = WiFi.localIP();
    bcast[3] = 255;
    g_udp.beginPacket(bcast, UDP_BEACON_PORT);
    g_udp.write(reinterpret_cast<const uint8_t*>(json.c_str()), json.length());
    g_udp.endPacket();

    // Also unicast directly to last-seen NAS IP for cross-VLAN/Docker bridge reliability
    if (g_nasIp != IPAddress(0, 0, 0, 0)) {
        g_udp.beginPacket(g_nasIp, UDP_BEACON_PORT);
        g_udp.write(reinterpret_cast<const uint8_t*>(json.c_str()), json.length());
        g_udp.endPacket();
    }
}

void setupHttpServer() {
    g_http.on("/", HTTP_GET, []() {
        String html = "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                      "<title>ESP32-C3 Relay</title></head><body style='font-family:sans-serif;max-width:520px;margin:20px auto;padding:0 12px'>"
                      "<h2>ESP32-C3 独立中继站 (Wi-Fi ↔ ESP-NOW)</h2>"
                      "<pre style='background:#f4f4f4;padding:10px;border-radius:8px;overflow:auto'>" + buildStatusJson() + "</pre>"
                      "<form method='POST' action='/config'>"
                      "<p>Wi-Fi SSID:<br><input name='ssid' value='" + g_wifiSsid + "' style='width:100%;padding:6px'></p>"
                      "<p>Wi-Fi 密码 (留空不修改):<br><input name='pass' type='password' style='width:100%;padding:6px'></p>"
                      "<p>ESP-NOW 发射功率 (dBm):<br><select name='tx' style='width:100%;padding:6px'>"
                      "<option value='19.5'" + String(g_txQdbm >= 76 ? " selected" : "") + ">19.5 dBm (推荐·实测0%丢包)</option>"
                      "<option value='15.0'" + String(g_txQdbm >= 58 && g_txQdbm < 76 ? " selected" : "") + ">15.0 dBm</option>"
                      "<option value='11.0'" + String(g_txQdbm >= 42 && g_txQdbm < 58 ? " selected" : "") + ">11.0 dBm</option>"
                      "<option value='8.5'" + String(g_txQdbm < 42 ? " selected" : "") + ">8.5 dBm</option>"
                      "</select></p>"
                      "<button type='submit' style='padding:8px 16px'>保存并重启</button></form>"
                      "<p style='margin-top:16px'><a href='/update'>打开 ElegantOTA 无线升级 (/update)</a> | <a href='/status'>JSON /status</a></p>"
                      "</body></html>";
        g_http.send(200, "text/html", html);
    });
    g_http.on("/status", HTTP_GET, []() {
        g_http.sendHeader("Access-Control-Allow-Origin", "*");
        g_http.send(200, "application/json", buildStatusJson());
    });
    g_http.on("/config", HTTP_POST, []() {
        String s = g_http.arg("ssid");
        String p = g_http.arg("pass");
        String tx = g_http.arg("tx");
        s.trim();
        if (s.length() > 0) {
            saveWifiCredentials(s, p.length() > 0 ? p : g_wifiPass);
        }
        if (tx.length() > 0) {
            float dbm = tx.toFloat();
            g_txQdbm = static_cast<uint8_t>(constrain(static_cast<int>(dbm * 4.0f + 0.5f), 34, 78));
            savePeerConfig();
        }
        g_http.send(200, "text/plain", "Saved! Rebooting...");
        delay(400);
        ESP.restart();
    });
    ElegantOTA.begin(&g_http);
    g_http.begin();
}

void initWifiAndEspNow() {
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, false);
    delay(100);

    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
    esp_wifi_get_mac(WIFI_IF_STA, g_selfMac);

    if (g_wifiSsid.length() > 0) {
        WiFi.begin(g_wifiSsid.c_str(), g_wifiPass.c_str());
        uint32_t t0 = millis();
        while (millis() - t0 < 12000) {
            if (WiFi.status() == WL_CONNECTED) {
                g_wifiOnline = true;
                break;
            }
            delay(200);
        }
    }

    if (g_wifiOnline) {
        g_channel = static_cast<uint8_t>(WiFi.channel());
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
        g_udp.begin(UDP_BRIDGE_PORT);
    } else {
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP("Espresso-Relay-Setup", "12345678", ESPNOW_DEFAULT_CHANNEL);
        g_apFallback = true;
        g_channel    = ESPNOW_DEFAULT_CHANNEL;
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
    }

    espnow_install_rssi_sniffer();

    if (esp_now_init() != ESP_OK) {
        delay(1000);
        ESP.restart();
    }
    esp_now_register_recv_cb(onEspNowRecv);
    espnow_ensure_peer(ESPNOW_BROADCAST_MAC);
    if (g_paired) {
        espnow_ensure_peer(g_peerMac);
    }
    setupHttpServer();
}

void handleSerialCli(String line) {
    line.trim();
    if (line.equalsIgnoreCase("INFO")) {
        Serial.println(buildStatusJson());
    } else if (line.startsWith("SET_WIFI ") || line.startsWith("set_wifi ")) {
        String rest = line.substring(9);
        rest.trim();
        int sp = rest.indexOf(' ');
        if (sp > 0) {
            saveWifiCredentials(rest.substring(0, sp), rest.substring(sp + 1));
            Serial.println("{\"type\":\"wifi_saved\",\"rebooting\":1}");
            delay(300);
            ESP.restart();
        }
    }
}

} // namespace

void setup() {
    btStop();
    Serial.begin(115200);
    delay(200);
    loadConfig();
    initWifiAndEspNow();
    Serial.println(buildStatusJson());
}

void loop() {
    if (!g_otaConfirmed && millis() > 3000) {
        esp_ota_mark_app_valid_cancel_rollback();
        g_otaConfirmed = true;
    }

    g_http.handleClient();
    ElegantOTA.loop();

    bool nowConn = (WiFi.status() == WL_CONNECTED);
    if (nowConn && !g_wifiOnline) {
        g_wifiOnline = true;
        g_channel    = static_cast<uint8_t>(WiFi.channel());
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
        g_udp.begin(UDP_BRIDGE_PORT);
    } else if (!nowConn && g_wifiOnline) {
        g_wifiOnline = false;
    }
    if (!g_wifiOnline && !g_apFallback && g_wifiSsid.length() > 0 && millis() - g_lastWifiTry > WIFI_RECONNECT_MS) {
        g_lastWifiTry = millis();
        WiFi.reconnect();
    }

    if (g_gotPairReq) {
        g_gotPairReq = false;
        if (!g_paired || memcmp(g_pairReqMac, g_peerMac, 6) == 0) {
            replyPairAck(g_pairReqMac);
        }
    }

    // Flush queued ESP-NOW frames -> Armbian NAS UDP
    while (g_fwdTail != g_fwdHead) {
        UdpFwdItem& item = g_fwdQ[g_fwdTail];
        if (g_wifiOnline && g_nasPort != 0) {
            g_udp.beginPacket(g_nasIp, g_nasPort);
            g_udp.write(item.data, item.len);
            g_udp.endPacket();
            g_statUdpTx++;
        }
        g_fwdTail = (g_fwdTail + 1) % FWD_Q_CAP;
    }

    // Receive UDP packets from Armbian NAS -> forward to Coffee ESP32 via ESP-NOW
    if (g_wifiOnline) {
        int pktLen = g_udp.parsePacket();
        if (pktLen > 0) {
            uint8_t rxBuf[260];
            int n = g_udp.read(rxBuf, sizeof(rxBuf));
            if (n > 0) {
                g_nasIp       = g_udp.remoteIP();
                g_nasPort     = g_udp.remotePort();
                g_lastNasRxMs = millis();
                g_statUdpRx++;

                // Check if text command (e.g. "INFO\n") or binary ESP-NOW frame
                if (n >= 2 && rxBuf[0] == ESPNOW_MAGIC_0 && rxBuf[1] == ESPNOW_MAGIC_1) {
                    if (g_paired) {
                        esp_now_send(g_peerMac, rxBuf, static_cast<size_t>(n));
                        g_statEspNowTx++;
                    }
                } else {
                    rxBuf[n < 259 ? n : 259] = '\0';
                    String s(reinterpret_cast<const char*>(rxBuf));
                    s.trim();
                    if (s.equalsIgnoreCase("INFO")) {
                        String resp = buildStatusJson() + "\n";
                        g_udp.beginPacket(g_nasIp, g_nasPort);
                        g_udp.write(reinterpret_cast<const uint8_t*>(resp.c_str()), resp.length());
                        g_udp.endPacket();
                    }
                }
            }
        }
    }

    // Periodic discovery beacon
    if (g_wifiOnline && millis() - g_lastBeaconMs >= BEACON_INTERVAL_MS) {
        g_lastBeaconMs = millis();
        sendBeaconToNas();
    }

    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            handleSerialCli(g_cliLine);
            g_cliLine = "";
        } else if (g_cliLine.length() < 128) {
            g_cliLine += c;
        }
    }

    delay(1);
}
