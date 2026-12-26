#include <Arduino.h>
#include <ElegantOTA.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_now.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>
#include <algorithm>
#include <vector>

#include "espnow_link_proto.h"

// ============================================================================
// Stage 1 Relay Benchmark Firmware — Stamp ESP32-C3 Wi-Fi <-> ESP-NOW Relay
// Powered by a standalone 5V USB charger at an optimal mid-point spot.
//   - Connects to home 2.4G Wi-Fi (ch 1) as STA -> talks UDP (port 8095) to NAS
//   - Runs standard 802.11b/g/n ESP-NOW on the same channel to Coffee ESP32-C3
//   - Broadcasts discovery beacon every 5s to UDP port 8096 (NAS auto-detect)
//   - Hosts WebServer(80) + ElegantOTA (/update) + Wi-Fi setup AP fallback
//   - Also accepts identical CLI commands over USB-CDC (SET_WIFI, INFO, etc.)
//   - Zero GPIOs used; btStop() enabled.
// ============================================================================

namespace {

constexpr uint8_t  ROLE_NAS_RELAY        = 2;
constexpr uint16_t UDP_CMD_PORT          = 8095;
constexpr uint16_t UDP_BEACON_PORT       = 8096;
constexpr uint32_t BEACON_INTERVAL_MS    = 5000;
constexpr uint32_t WIFI_RECONNECT_MS     = 15000;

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
uint8_t     g_txQdbm       = ESPNOW_DEFAULT_TX_QDBM;
bool        g_lrMode       = ESPNOW_DEFAULT_LR_MODE;
uint16_t    g_txSeq        = 0;

bool        g_otaConfirmed = false;
String      g_cliLine;

// Pairing callback state
volatile bool g_gotPairReq    = false;
uint8_t       g_pairReqMac[6] = {0};

// Ping/Pong state
volatile bool     g_gotPong        = false;
volatile uint16_t g_pongSeq        = 0;
PongPayload       g_pongPayload    = {};
volatile int8_t   g_pongDongleRssi = -127;
volatile uint32_t g_pongRxUs       = 0;

// RF switch ACK state
volatile bool     g_gotRfAck       = false;
volatile uint16_t g_rfAckSeq       = 0;

// Recovery ACK state
volatile bool     g_gotRecoveryAck = false;

// Stream receive stats
volatile bool     g_streamListening     = false;
volatile uint32_t g_streamRxCount       = 0;
volatile uint32_t g_streamOutOfOrder    = 0;
volatile uint32_t g_streamMaxGap        = 0;
volatile int32_t  g_streamLastIdx       = -1;
volatile int32_t  g_streamDongleRssiSum = 0;
volatile int32_t  g_streamNodeRssiSum   = 0;
volatile uint32_t g_streamLastRxMs      = 0;

// Active reply destination (USB-CDC and/or UDP requester)
bool      g_replyToUdp = false;
IPAddress g_udpReplyIp;
uint16_t  g_udpReplyPort = 0;

void sendReplyLine(const String& line) {
    Serial.println(line);
    if (g_replyToUdp && g_wifiOnline && g_udpReplyPort != 0) {
        g_udp.beginPacket(g_udpReplyIp, g_udpReplyPort);
        g_udp.write(reinterpret_cast<const uint8_t*>(line.c_str()), line.length());
        g_udp.write('\n');
        g_udp.endPacket();
    }
}

void loadConfig() {
    g_prefs.begin("espnow_r1", true);
    if (g_prefs.getBytesLength("peer") == 6) {
        g_prefs.getBytes("peer", g_peerMac, 6);
        g_paired = espnow_mac_valid(g_peerMac);
    }
    g_channel = g_prefs.getUChar("ch", ESPNOW_DEFAULT_CHANNEL);
    g_txQdbm  = g_prefs.getUChar("tx", ESPNOW_DEFAULT_TX_QDBM);
    g_lrMode  = false; // Relay always uses standard 11b/g/n to coexist with router Wi-Fi
    g_prefs.end();

    g_prefs.begin("relay_wifi", true);
    g_wifiSsid = g_prefs.getString("ssid", "");
    g_wifiPass = g_prefs.getString("pass", "");
    g_prefs.end();

    // Fallback: reuse credentials if previously stored in "espresso" namespace
    if (g_wifiSsid.length() == 0) {
        g_prefs.begin("espresso", true);
        g_wifiSsid = g_prefs.getString("ssid", "");
        g_wifiPass = g_prefs.getString("pass", "");
        g_prefs.end();
    }
}

void saveConfig() {
    g_prefs.begin("espnow_r1", false);
    if (g_paired) {
        g_prefs.putBytes("peer", g_peerMac, 6);
    } else {
        g_prefs.remove("peer");
    }
    g_prefs.putUChar("ch", g_channel);
    g_prefs.putUChar("tx", g_txQdbm);
    g_prefs.putBool("lr", false);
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

void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    EspNowFrameHeader hdr;
    const uint8_t* payload = nullptr;
    if (!espnow_parse_frame(data, static_cast<size_t>(len), hdr, payload)) {
        return;
    }

    const int8_t rssi = espnow_rssi_tracker().lastRssi;

    switch (hdr.type) {
        case MSG_PAIR_REQ: {
            if (hdr.len == sizeof(PairPayload)) {
                memcpy(g_pairReqMac, mac, 6);
                g_gotPairReq = true;
            }
            break;
        }
        case MSG_PONG: {
            if (hdr.len == sizeof(PongPayload)) {
                memcpy(&g_pongPayload, payload, sizeof(PongPayload));
                g_pongSeq        = hdr.seq;
                g_pongDongleRssi = rssi;
                g_pongRxUs       = micros();
                g_gotPong        = true;
            }
            break;
        }
        case MSG_SET_RF_ACK: {
            g_rfAckSeq = hdr.seq;
            g_gotRfAck = true;
            break;
        }
        case MSG_RECOVERY_ACK: {
            g_gotRecoveryAck = true;
            break;
        }
        case MSG_STREAM_DATA: {
            if (g_streamListening && hdr.len >= sizeof(StreamDataHeader)) {
                StreamDataHeader sh;
                memcpy(&sh, payload, sizeof(sh));
                g_streamRxCount       = g_streamRxCount + 1;
                g_streamDongleRssiSum = g_streamDongleRssiSum + rssi;
                g_streamNodeRssiSum   = g_streamNodeRssiSum + sh.node_rx_rssi;
                g_streamLastRxMs      = millis();
                if (g_streamLastIdx >= 0) {
                    int32_t diff = static_cast<int32_t>(sh.idx) - g_streamLastIdx;
                    if (diff <= 0) {
                        g_streamOutOfOrder = g_streamOutOfOrder + 1;
                    } else if (diff > 1) {
                        uint32_t gap = static_cast<uint32_t>(diff - 1);
                        if (gap > g_streamMaxGap) g_streamMaxGap = gap;
                    }
                }
                g_streamLastIdx = sh.idx;
            }
            break;
        }
        default:
            break;
    }
}

String buildInfoJson() {
    char selfStr[18], peerStr[18];
    espnow_mac_to_str(g_selfMac, selfStr);
    espnow_mac_to_str(g_peerMac, peerStr);
    String ipStr = g_wifiOnline ? WiFi.localIP().toString() : (g_apFallback ? WiFi.softAPIP().toString() : "0.0.0.0");
    int wifiRssi = g_wifiOnline ? WiFi.RSSI() : -127;
    uint8_t activeCh = g_wifiOnline ? static_cast<uint8_t>(WiFi.channel()) : g_channel;

    char buf[320];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"info\",\"role\":\"bench_relay\",\"mac\":\"%s\",\"paired\":%u,\"peer\":\"%s\","
             "\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":0,\"last_rssi\":%d,"
             "\"wifi\":%u,\"ip\":\"%s\",\"wifi_rssi\":%d,\"ssid\":\"%s\"}",
             selfStr, g_paired ? 1 : 0, peerStr,
             activeCh, g_txQdbm / 4.0f, static_cast<int>(espnow_rssi_tracker().lastRssi),
             g_wifiOnline ? 1 : 0, ipStr.c_str(), wifiRssi, g_wifiSsid.c_str());
    return String(buf);
}

void setupHttpServer() {
    g_http.on("/", HTTP_GET, []() {
        String html = "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                      "<title>ESP32-C3 Relay Setup</title></head><body style='font-family:sans-serif;max-width:480px;margin:20px auto;padding:0 12px'>"
                      "<h2>ESP32-C3 Wi-Fi ↔ ESP-NOW Relay</h2>"
                      "<pre style='background:#f4f4f4;padding:10px;overflow:auto'>" + buildInfoJson() + "</pre>"
                      "<form method='POST' action='/wifi'>"
                      "<p>Wi-Fi SSID:<br><input name='ssid' value='" + g_wifiSsid + "' style='width:100%;padding:6px'></p>"
                      "<p>Wi-Fi Password:<br><input name='pass' type='password' style='width:100%;padding:6px'></p>"
                      "<button type='submit' style='padding:8px 16px'>Save & Reboot</button></form>"
                      "<p style='margin-top:16px'><a href='/update'>Open ElegantOTA (/update)</a> | <a href='/status'>JSON /status</a></p>"
                      "</body></html>";
        g_http.send(200, "text/html", html);
    });
    g_http.on("/status", HTTP_GET, []() {
        g_http.send(200, "application/json", buildInfoJson());
    });
    g_http.on("/wifi", HTTP_POST, []() {
        String s = g_http.arg("ssid");
        String p = g_http.arg("pass");
        s.trim();
        if (s.length() == 0) {
            g_http.send(400, "text/plain", "SSID required");
            return;
        }
        saveWifiCredentials(s, p);
        g_http.send(200, "text/plain", "Saved! Rebooting...");
        delay(500);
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

    g_wifiOnline = false;
    g_apFallback = false;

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
        g_udp.begin(UDP_CMD_PORT);
    } else {
        // Start setup AP on ch 1 so user can configure Wi-Fi via phone/PC while ESP-NOW still runs on ch 1
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP("Espresso-Relay-Setup", "12345678", ESPNOW_DEFAULT_CHANNEL);
        g_apFallback = true;
        g_channel    = ESPNOW_DEFAULT_CHANNEL;
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
    }

    espnow_install_rssi_sniffer();

    if (esp_now_init() != ESP_OK) {
        Serial.println("{\"type\":\"err\",\"msg\":\"esp_now_init_failed\"}");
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

void sendDiscoveryBeacon() {
    if (!g_wifiOnline) return;
    String info = buildInfoJson();
    IPAddress bcast = WiFi.localIP();
    bcast[3] = 255;
    g_udp.beginPacket(bcast, UDP_BEACON_PORT);
    g_udp.write(reinterpret_cast<const uint8_t*>(info.c_str()), info.length());
    g_udp.endPacket();
}

void replyPairAck(const uint8_t targetMac[6]) {
    memcpy(g_peerMac, targetMac, 6);
    g_paired = true;
    espnow_ensure_peer(g_peerMac);
    saveConfig();

    PairPayload pp;
    pp.role    = ROLE_NAS_RELAY;
    pp.channel = g_wifiOnline ? static_cast<uint8_t>(WiFi.channel()) : g_channel;
    pp.lr_mode = 0;
    pp.tx_qdbm = g_txQdbm;
    memcpy(pp.mac, g_selfMac, 6);

    uint8_t buf[64];
    size_t n = espnow_build_frame(buf, sizeof(buf), MSG_PAIR_ACK, ++g_txSeq, &pp, sizeof(pp));
    if (n > 0) {
        // Send 3 times spaced 20ms apart for high pairing reliability
        for (int i = 0; i < 3; ++i) {
            esp_now_send(g_peerMac, buf, n);
            delay(20);
        }
    }

    char peerStr[18];
    espnow_mac_to_str(g_peerMac, peerStr);
    char msg[128];
    snprintf(msg, sizeof(msg), "{\"type\":\"paired\",\"peer\":\"%s\",\"ch\":%u,\"lr\":0}", peerStr, pp.channel);
    sendReplyLine(String(msg));
}

void runPingBench(uint16_t count, uint16_t intervalMs) {
    if (!g_paired) {
        sendReplyLine("{\"type\":\"err\",\"msg\":\"not_paired\"}");
        return;
    }
    if (count == 0) count = 200;
    if (count > 1000) count = 1000;
    if (intervalMs < 10) intervalMs = 10;

    std::vector<float> rtts;
    rtts.reserve(count);

    uint32_t recvCnt       = 0;
    uint32_t consecLoss    = 0;
    uint32_t maxConsecLoss = 0;
    int32_t  dongleRssiSum = 0;
    int32_t  nodeRssiSum   = 0;
    uint8_t  activeCh      = g_wifiOnline ? static_cast<uint8_t>(WiFi.channel()) : g_channel;

    for (uint16_t i = 0; i < count; ++i) {
        uint16_t seq = ++g_txSeq;
        PingPayload pp;
        pp.tx_us    = micros();
        pp.channel  = activeCh;
        pp.tx_qdbm  = g_txQdbm;
        pp.lr_mode  = 0;
        pp.reserved = 0;

        uint8_t buf[64];
        size_t n = espnow_build_frame(buf, sizeof(buf), MSG_PING, seq, &pp, sizeof(pp));
        g_gotPong = false;

        uint32_t tSendMs = millis();
        esp_now_send(g_peerMac, buf, n);

        bool ok = false;
        while (millis() - tSendMs < 250) {
            if (g_gotPong && g_pongSeq == seq) {
                ok = true;
                break;
            }
            delay(1);
        }

        if (ok) {
            float rttMs = static_cast<float>(g_pongRxUs - pp.tx_us) / 1000.0f;
            if (rttMs < 0.0f || rttMs > 500.0f) rttMs = static_cast<float>(millis() - tSendMs);
            rtts.push_back(rttMs);
            recvCnt++;
            consecLoss = 0;
            dongleRssiSum += g_pongDongleRssi;
            nodeRssiSum   += g_pongPayload.node_rx_rssi;
        } else {
            consecLoss++;
            if (consecLoss > maxConsecLoss) maxConsecLoss = consecLoss;
        }

        while (millis() - tSendMs < intervalMs) {
            delay(1);
        }
    }

    float rttMin = 0, rttMed = 0, rttP95 = 0, rttMax = 0;
    if (!rtts.empty()) {
        std::sort(rtts.begin(), rtts.end());
        rttMin = rtts.front();
        rttMed = rtts[rtts.size() / 2];
        rttP95 = rtts[(rtts.size() * 95) / 100];
        rttMax = rtts.back();
    }
    float lossPct = 100.0f * static_cast<float>(count - recvCnt) / static_cast<float>(count);
    float dRssi   = recvCnt > 0 ? static_cast<float>(dongleRssiSum) / recvCnt : -127.0f;
    float nRssi   = recvCnt > 0 ? static_cast<float>(nodeRssiSum) / recvCnt : -127.0f;
    int wifiRssi  = g_wifiOnline ? WiFi.RSSI() : -127;

    char out[320];
    snprintf(out, sizeof(out),
             "{\"type\":\"ping_done\",\"sent\":%u,\"recv\":%lu,\"loss_pct\":%.2f,"
             "\"max_consec_loss\":%lu,\"rtt_min_ms\":%.2f,\"rtt_med_ms\":%.2f,"
             "\"rtt_p95_ms\":%.2f,\"rtt_max_ms\":%.2f,\"dongle_rssi\":%.1f,"
             "\"node_rssi\":%.1f,\"wifi_rssi\":%d,\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":0}",
             count, static_cast<unsigned long>(recvCnt), lossPct,
             static_cast<unsigned long>(maxConsecLoss),
             rttMin, rttMed, rttP95, rttMax, dRssi, nRssi, wifiRssi,
             activeCh, g_txQdbm / 4.0f);
    sendReplyLine(String(out));
}

void runStreamBench(uint16_t count, uint16_t intervalMs, uint8_t payloadLen) {
    if (!g_paired) {
        sendReplyLine("{\"type\":\"err\",\"msg\":\"not_paired\"}");
        return;
    }
    if (count == 0) count = 500;
    if (intervalMs < 10) intervalMs = 40;
    if (payloadLen < 16) payloadLen = 90;
    if (payloadLen > ESPNOW_MAX_PAYLOAD) payloadLen = ESPNOW_MAX_PAYLOAD;

    g_streamRxCount       = 0;
    g_streamOutOfOrder    = 0;
    g_streamMaxGap        = 0;
    g_streamLastIdx       = -1;
    g_streamDongleRssiSum = 0;
    g_streamNodeRssiSum   = 0;
    g_streamLastRxMs      = millis();
    g_streamListening     = true;

    StreamStartPayload sp;
    sp.count       = count;
    sp.interval_ms = intervalMs;
    sp.payload_len = payloadLen;
    sp.reserved    = 0;

    uint8_t buf[64];
    size_t n = espnow_build_frame(buf, sizeof(buf), MSG_STREAM_START, ++g_txSeq, &sp, sizeof(sp));
    esp_now_send(g_peerMac, buf, n);

    uint32_t expectedMs = static_cast<uint32_t>(count) * intervalMs + 1500;
    uint32_t t0 = millis();
    while (millis() - t0 < expectedMs) {
        if (g_streamRxCount >= count) break;
        if (g_streamLastIdx >= static_cast<int32_t>(count - 1) && millis() - g_streamLastRxMs > 300) break;
        delay(5);
    }
    g_streamListening = false;

    uint32_t rx      = g_streamRxCount;
    float    lossPct = 100.0f * static_cast<float>(count > rx ? (count - rx) : 0) / static_cast<float>(count);
    float    dRssi   = rx > 0 ? static_cast<float>(g_streamDongleRssiSum) / rx : -127.0f;
    float    nRssi   = rx > 0 ? static_cast<float>(g_streamNodeRssiSum) / rx : -127.0f;
    uint8_t  activeCh = g_wifiOnline ? static_cast<uint8_t>(WiFi.channel()) : g_channel;

    char out[320];
    snprintf(out, sizeof(out),
             "{\"type\":\"stream_done\",\"expected\":%u,\"recv\":%lu,\"loss_pct\":%.2f,"
             "\"max_gap\":%lu,\"ooo\":%lu,\"payload_len\":%u,\"interval_ms\":%u,"
             "\"dongle_rssi\":%.1f,\"node_rssi\":%.1f,\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":0}",
             count, static_cast<unsigned long>(rx), lossPct,
             static_cast<unsigned long>(g_streamMaxGap),
             static_cast<unsigned long>(g_streamOutOfOrder),
             payloadLen, intervalMs, dRssi, nRssi,
             activeCh, g_txQdbm / 4.0f);
    sendReplyLine(String(out));
}

void runSetRf(uint8_t ch, float txDbm, bool remoteSync) {
    uint8_t qdbm = static_cast<uint8_t>(constrain(static_cast<int>(txDbm * 4.0f + 0.5f), 8, 78));
    // When connected to Wi-Fi router, channel MUST remain on the router's channel
    if (g_wifiOnline) {
        ch = static_cast<uint8_t>(WiFi.channel());
    } else if (ch < 1 || ch > 13) {
        ch = ESPNOW_DEFAULT_CHANNEL;
    }

    if (remoteSync) {
        if (!g_paired) {
            sendReplyLine("{\"type\":\"err\",\"msg\":\"not_paired\"}");
            return;
        }
        SetRfPayload rf;
        rf.channel  = ch;
        rf.tx_qdbm  = qdbm;
        rf.lr_mode  = 0;
        rf.reserved = 0;

        uint16_t seq = ++g_txSeq;
        uint8_t buf[32];
        size_t n = espnow_build_frame(buf, sizeof(buf), MSG_SET_RF, seq, &rf, sizeof(rf));

        bool acked = false;
        for (int attempt = 0; attempt < 3 && !acked; ++attempt) {
            g_gotRfAck = false;
            esp_now_send(g_peerMac, buf, n);
            uint32_t t0 = millis();
            while (millis() - t0 < 300) {
                if (g_gotRfAck && g_rfAckSeq == seq) {
                    acked = true;
                    break;
                }
                delay(2);
            }
        }
        if (!acked) {
            sendReplyLine("{\"type\":\"err\",\"msg\":\"set_rf_no_ack\"}");
            return;
        }
        delay(60);
    }

    g_channel = ch;
    g_txQdbm  = qdbm;
    esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
    saveConfig();

    char out[128];
    snprintf(out, sizeof(out),
             "{\"type\":\"rf_ok\",\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":0,\"remote\":%u}",
             g_channel, g_txQdbm / 4.0f, remoteSync ? 1 : 0);
    sendReplyLine(String(out));
}

void runRecovery() {
    if (!g_paired) {
        sendReplyLine("{\"type\":\"err\",\"msg\":\"not_paired\"}");
        return;
    }
    uint8_t buf[32];
    size_t n = espnow_build_frame(buf, sizeof(buf), MSG_RECOVERY_WIFI, ++g_txSeq, nullptr, 0);
    g_gotRecoveryAck = false;
    esp_now_send(g_peerMac, buf, n);
    uint32_t t0 = millis();
    while (millis() - t0 < 500) {
        if (g_gotRecoveryAck) break;
        delay(5);
    }
    char out[64];
    snprintf(out, sizeof(out), "{\"type\":\"recovery\",\"acked\":%u}", g_gotRecoveryAck ? 1 : 0);
    sendReplyLine(String(out));
}

void handleCliLine(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("INFO")) {
        sendReplyLine(buildInfoJson());
    } else if (line.equalsIgnoreCase("UNPAIR")) {
        memset(g_peerMac, 0, 6);
        g_paired = false;
        saveConfig();
        sendReplyLine("{\"type\":\"unpaired\"}");
    } else if (line.equalsIgnoreCase("PAIR")) {
        memset(g_peerMac, 0, 6);
        g_paired = false;
        saveConfig();
        sendReplyLine("{\"type\":\"pairing_wait\"}");
    } else if (line.startsWith("SET_WIFI ") || line.startsWith("set_wifi ")) {
        String rest = line.substring(9);
        rest.trim();
        int sp = rest.indexOf(' ');
        if (sp > 0) {
            String s = rest.substring(0, sp);
            String p = rest.substring(sp + 1);
            p.trim();
            saveWifiCredentials(s, p);
            sendReplyLine("{\"type\":\"wifi_saved\",\"rebooting\":1}");
            delay(300);
            ESP.restart();
        } else {
            sendReplyLine("{\"type\":\"err\",\"msg\":\"usage: SET_WIFI <ssid> <pass>\"}");
        }
    } else if (line.startsWith("PING") || line.startsWith("ping")) {
        int cnt = 200, iv = 40;
        sscanf(line.c_str() + 4, "%d %d", &cnt, &iv);
        runPingBench(static_cast<uint16_t>(cnt), static_cast<uint16_t>(iv));
    } else if (line.startsWith("STREAM") || line.startsWith("stream")) {
        int cnt = 500, iv = 40, plen = 90;
        sscanf(line.c_str() + 6, "%d %d %d", &cnt, &iv, &plen);
        runStreamBench(static_cast<uint16_t>(cnt), static_cast<uint16_t>(iv), static_cast<uint8_t>(plen));
    } else if (line.startsWith("SET_RF") || line.startsWith("set_rf")) {
        int ch = 1, lr = 0;
        float tx = 8.5f;
        if (sscanf(line.c_str() + 6, "%d %f %d", &ch, &tx, &lr) >= 1) {
            runSetRf(static_cast<uint8_t>(ch), tx, true);
        } else {
            sendReplyLine("{\"type\":\"err\",\"msg\":\"usage: SET_RF <ch> <tx_dbm> [0]\"}");
        }
    } else if (line.startsWith("LOCAL_RF") || line.startsWith("local_rf")) {
        int ch = 1, lr = 0;
        float tx = 8.5f;
        if (sscanf(line.c_str() + 8, "%d %f %d", &ch, &tx, &lr) >= 1) {
            runSetRf(static_cast<uint8_t>(ch), tx, false);
        } else {
            sendReplyLine("{\"type\":\"err\",\"msg\":\"usage: LOCAL_RF <ch> <tx_dbm> [0]\"}");
        }
    } else if (line.equalsIgnoreCase("RECOVERY")) {
        runRecovery();
    } else {
        sendReplyLine("{\"type\":\"err\",\"msg\":\"unknown_cmd\"}");
    }
}

} // namespace

void setup() {
    btStop();
    Serial.begin(115200);
    delay(200);

    loadConfig();
    initWifiAndEspNow();
    Serial.println(buildInfoJson());
}

void loop() {
    if (!g_otaConfirmed && millis() > 3000) {
        esp_ota_mark_app_valid_cancel_rollback();
        g_otaConfirmed = true;
    }

    g_http.handleClient();
    ElegantOTA.loop();

    // Maintain Wi-Fi connection status
    bool nowConnected = (WiFi.status() == WL_CONNECTED);
    if (nowConnected && !g_wifiOnline) {
        g_wifiOnline = true;
        g_channel    = static_cast<uint8_t>(WiFi.channel());
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_max_tx_power(static_cast<int8_t>(g_txQdbm));
        g_udp.begin(UDP_CMD_PORT);
    } else if (!nowConnected && g_wifiOnline) {
        g_wifiOnline = false;
    }

    if (!g_wifiOnline && !g_apFallback && g_wifiSsid.length() > 0 && millis() - g_lastWifiTry > WIFI_RECONNECT_MS) {
        g_lastWifiTry = millis();
        WiFi.reconnect();
    }

    // Periodic UDP discovery beacon for Armbian NAS
    if (g_wifiOnline && millis() - g_lastBeaconMs >= BEACON_INTERVAL_MS) {
        g_lastBeaconMs = millis();
        sendDiscoveryBeacon();
    }

    if (g_gotPairReq) {
        g_gotPairReq = false;
        if (!g_paired || memcmp(g_pairReqMac, g_peerMac, 6) == 0) {
            g_replyToUdp = false;
            replyPairAck(g_pairReqMac);
        }
    }

    // Handle UDP commands from Armbian NAS / PC
    if (g_wifiOnline) {
        int pktLen = g_udp.parsePacket();
        if (pktLen > 0) {
            char rxBuf[160];
            int n = g_udp.read(rxBuf, sizeof(rxBuf) - 1);
            if (n > 0) {
                rxBuf[n] = '\0';
                g_replyToUdp   = true;
                g_udpReplyIp   = g_udp.remoteIP();
                g_udpReplyPort = g_udp.remotePort();
                handleCliLine(String(rxBuf));
                g_replyToUdp = false;
            }
        }
    }

    // Handle USB-CDC commands
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            g_replyToUdp = false;
            handleCliLine(g_cliLine);
            g_cliLine = "";
        } else if (g_cliLine.length() < 128) {
            g_cliLine += c;
        }
    }

    delay(1);
}
