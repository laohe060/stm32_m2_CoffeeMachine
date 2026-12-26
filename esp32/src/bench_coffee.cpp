#include <Arduino.h>
#include <ElegantOTA.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>

#include "espnow_link_proto.h"

// ============================================================================
// Stage 1 Benchmark Firmware — Coffee Machine ESP32-C3 Node
// Hardware Redlines:
//   - NEVER touch GPIO0/1/2/8/9/20/21
//   - Leave STM32 pins (GPIO4/5/6/7) untouched/safe (GPIO5 high-Z INPUT)
//   - Call btStop() to keep 2.4G RF clean
//   - Built-in MSG_RECOVERY_WIFI -> 5-minute Wi-Fi/AP ElegantOTA fallback
// ============================================================================

namespace {

constexpr uint8_t  ROLE_COFFEE_NODE       = 1;
constexpr uint32_t RECOVERY_TIMEOUT_MS    = 300000; // 5 minutes

Preferences g_prefs;
uint8_t     g_selfMac[6] = {0};
uint8_t     g_peerMac[6] = {0};
bool        g_paired     = false;

uint8_t     g_channel    = ESPNOW_DEFAULT_CHANNEL;
uint8_t     g_txQdbm     = ESPNOW_DEFAULT_TX_QDBM;
bool        g_lrMode     = ESPNOW_DEFAULT_LR_MODE;
uint16_t    g_txSeq      = 0;

bool        g_otaConfirmed = false;

// Pending actions deferred from ESP-NOW RX callback to loop()
volatile bool     g_pendingPairAck     = false;
uint8_t           g_pendingPeerMac[6]  = {0};
volatile uint8_t  g_pendingPeerCh      = ESPNOW_DEFAULT_CHANNEL;
volatile uint8_t  g_pendingPeerLr      = 1;
volatile uint8_t  g_pendingPeerTx      = ESPNOW_DEFAULT_TX_QDBM;

volatile bool     g_pendingPing        = false;
uint16_t          g_pendingPingSeq     = 0;
PingPayload       g_pendingPingPayload = {};
volatile int8_t   g_pendingPingRssi    = -127;

volatile bool     g_pendingRfSwitch    = false;
SetRfPayload      g_pendingRfPayload   = {};
uint16_t          g_pendingRfSeq       = 0;

volatile bool     g_pendingStreamStart = false;
StreamStartPayload g_streamCfg         = {};
bool              g_streamActive       = false;
uint16_t          g_streamIdx          = 0;
uint32_t          g_streamNextMs       = 0;

volatile bool     g_pendingRecovery    = false;
bool              g_recoveryMode       = false;
uint32_t          g_recoveryStartMs    = 0;
WebServer         g_recoveryServer(80);

uint32_t          g_lastPairReqMs      = 0;

void loadConfig() {
    g_prefs.begin("espnow_r1", true);
    if (g_prefs.getBytesLength("peer") == 6) {
        g_prefs.getBytes("peer", g_peerMac, 6);
        g_paired = espnow_mac_valid(g_peerMac);
    }
    g_channel = g_prefs.getUChar("ch", ESPNOW_DEFAULT_CHANNEL);
    g_txQdbm  = g_prefs.getUChar("tx", ESPNOW_DEFAULT_TX_QDBM);
    g_lrMode  = g_prefs.getBool("lr", ESPNOW_DEFAULT_LR_MODE);
    g_prefs.end();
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
    g_prefs.putBool("lr", g_lrMode);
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
        case MSG_PAIR_ACK: {
            if (hdr.len == sizeof(PairPayload)) {
                PairPayload pp;
                memcpy(&pp, payload, sizeof(pp));
                memcpy(g_pendingPeerMac, mac, 6);
                g_pendingPeerCh  = pp.channel;
                g_pendingPeerLr  = pp.lr_mode;
                g_pendingPeerTx  = pp.tx_qdbm;
                g_pendingPairAck = true;
            }
            break;
        }
        case MSG_PING: {
            if (hdr.len == sizeof(PingPayload)) {
                // Auto-learn peer if ping arrived from a dongle
                if (!g_paired) {
                    memcpy(g_pendingPeerMac, mac, 6);
                    g_pendingPeerCh  = g_channel;
                    g_pendingPeerLr  = g_lrMode ? 1 : 0;
                    g_pendingPeerTx  = g_txQdbm;
                    g_pendingPairAck = true;
                }
                memcpy(&g_pendingPingPayload, payload, sizeof(PingPayload));
                g_pendingPingSeq  = hdr.seq;
                g_pendingPingRssi = rssi;
                g_pendingPing     = true;
            }
            break;
        }
        case MSG_STREAM_START: {
            if (hdr.len == sizeof(StreamStartPayload)) {
                memcpy(&g_streamCfg, payload, sizeof(StreamStartPayload));
                if (!g_paired) {
                    memcpy(g_pendingPeerMac, mac, 6);
                    g_pendingPeerCh  = g_channel;
                    g_pendingPeerLr  = g_lrMode ? 1 : 0;
                    g_pendingPeerTx  = g_txQdbm;
                    g_pendingPairAck = true;
                }
                g_pendingStreamStart = true;
            }
            break;
        }
        case MSG_SET_RF: {
            if (hdr.len == sizeof(SetRfPayload)) {
                if (!g_paired) {
                    memcpy(g_pendingPeerMac, mac, 6);
                    g_pendingPeerCh  = g_channel;
                    g_pendingPeerLr  = g_lrMode ? 1 : 0;
                    g_pendingPeerTx  = g_txQdbm;
                    g_pendingPairAck = true;
                }
                memcpy(&g_pendingRfPayload, payload, sizeof(SetRfPayload));
                g_pendingRfSeq    = hdr.seq;
                g_pendingRfSwitch = true;
            }
            break;
        }
        case MSG_RECOVERY_WIFI: {
            g_pendingRecovery = true;
            break;
        }
        default:
            break;
    }
}

void initEspNow() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, false); // Keep STA radio ON!
    delay(100);

    esp_wifi_start();
    esp_wifi_get_mac(WIFI_IF_STA, g_selfMac);
    espnow_install_rssi_sniffer();
    espnow_apply_rf(g_channel, g_txQdbm, g_lrMode);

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
}

void sendPairReq() {
    PairPayload pp;
    pp.role    = ROLE_COFFEE_NODE;
    pp.channel = g_channel;
    pp.lr_mode = g_lrMode ? 1 : 0;
    pp.tx_qdbm = g_txQdbm;
    memcpy(pp.mac, g_selfMac, 6);

    uint8_t buf[64];
    size_t n = espnow_build_frame(buf, sizeof(buf), MSG_PAIR_REQ, ++g_txSeq, &pp, sizeof(pp));
    if (n > 0) {
        esp_now_send(ESPNOW_BROADCAST_MAC, buf, n);
    }
}

void enterRecoveryWifi() {
    if (g_recoveryMode) return;
    g_recoveryMode    = true;
    g_recoveryStartMs = millis();

    // Send ACK before tearing down ESP-NOW
    if (g_paired) {
        uint8_t buf[32];
        size_t n = espnow_build_frame(buf, sizeof(buf), MSG_RECOVERY_ACK, ++g_txSeq, nullptr, 0);
        if (n > 0) {
            esp_now_send(g_peerMac, buf, n);
            delay(40);
        }
    }

    esp_now_deinit();
    esp_wifi_set_promiscuous(false);
    WiFi.mode(WIFI_STA);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    esp_wifi_set_max_tx_power(34); // 8.5 dBm safe default

    // Read existing Wi-Fi credentials saved by main firmware
    Preferences p;
    p.begin("espresso", true);
    String ssid = p.getString("ssid", "");
    String pass = p.getString("pass", "");
    p.end();

    bool connected = false;
    if (ssid.length() > 0) {
        WiFi.begin(ssid.c_str(), pass.c_str());
        uint32_t t0 = millis();
        while (millis() - t0 < 12000) {
            if (WiFi.status() == WL_CONNECTED) {
                connected = true;
                break;
            }
            delay(200);
        }
    }
    if (!connected) {
        WiFi.mode(WIFI_AP);
        WiFi.softAP("Espresso-Recovery", "12345678");
    }

    g_recoveryServer.on("/", HTTP_GET, []() {
        g_recoveryServer.send(200, "text/html",
            "<h3>Espresso-C3 Bench Recovery OTA</h3>"
            "<p><a href='/update'>Open ElegantOTA (/update)</a></p>");
    });
    ElegantOTA.begin(&g_recoveryServer);
    g_recoveryServer.begin();
}

} // namespace

void setup() {
    btStop();
    // Ensure STM32 NRST (GPIO5) stays high-Z input
    pinMode(5, INPUT);

    Serial.begin(115200);
    delay(200);

    loadConfig();
    initEspNow();

    char macStr[18];
    espnow_mac_to_str(g_selfMac, macStr);
    Serial.printf("{\"type\":\"boot\",\"role\":\"bench_coffee\",\"mac\":\"%s\",\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":%u,\"paired\":%u}\n",
                  macStr, g_channel, g_txQdbm / 4.0f, g_lrMode ? 1 : 0, g_paired ? 1 : 0);
}

void loop() {
    if (!g_otaConfirmed && millis() > 3000) {
        esp_ota_mark_app_valid_cancel_rollback();
        g_otaConfirmed = true;
    }

    if (g_recoveryMode) {
        g_recoveryServer.handleClient();
        ElegantOTA.loop();
        if (millis() - g_recoveryStartMs > RECOVERY_TIMEOUT_MS) {
            ESP.restart();
        }
        delay(2);
        return;
    }

    if (g_pendingRecovery) {
        g_pendingRecovery = false;
        enterRecoveryWifi();
        return;
    }

    if (g_pendingPairAck) {
        g_pendingPairAck = false;
        memcpy(g_peerMac, g_pendingPeerMac, 6);
        g_paired = espnow_mac_valid(g_peerMac);
        if (g_paired) {
            if (g_pendingPeerCh >= 1 && g_pendingPeerCh <= 13) {
                g_channel = g_pendingPeerCh;
            }
            espnow_apply_rf(g_channel, g_txQdbm, g_lrMode);
            espnow_ensure_peer(g_peerMac);
            saveConfig();
        }
    }

    if (g_pendingPing) {
        g_pendingPing = false;
        if (g_paired) {
            PongPayload pong;
            pong.echo_tx_us     = g_pendingPingPayload.tx_us;
            pong.node_rx_rssi   = g_pendingPingRssi;
            pong.channel        = g_channel;
            pong.tx_qdbm        = g_txQdbm;
            pong.lr_mode        = g_lrMode ? 1 : 0;
            pong.node_uptime_ms = millis();

            uint8_t buf[64];
            size_t n = espnow_build_frame(buf, sizeof(buf), MSG_PONG, g_pendingPingSeq, &pong, sizeof(pong));
            if (n > 0) {
                esp_now_send(g_peerMac, buf, n);
            }
        }
    }

    if (g_pendingRfSwitch) {
        g_pendingRfSwitch = false;
        if (g_paired) {
            uint8_t buf[32];
            size_t n = espnow_build_frame(buf, sizeof(buf), MSG_SET_RF_ACK, g_pendingRfSeq,
                                          &g_pendingRfPayload, sizeof(g_pendingRfPayload));
            if (n > 0) {
                esp_now_send(g_peerMac, buf, n);
                delay(35); // Allow ACK to transmit on old channel before switching
            }
        }
        g_channel = g_pendingRfPayload.channel;
        g_txQdbm  = g_pendingRfPayload.tx_qdbm;
        g_lrMode  = (g_pendingRfPayload.lr_mode != 0);
        espnow_apply_rf(g_channel, g_txQdbm, g_lrMode);
        saveConfig();
    }

    if (g_pendingStreamStart) {
        g_pendingStreamStart = false;
        if (g_paired && g_streamCfg.count > 0) {
            g_streamActive = true;
            g_streamIdx    = 0;
            g_streamNextMs = millis();
        }
    }

    if (g_streamActive) {
        uint32_t now = millis();
        if (static_cast<int32_t>(now - g_streamNextMs) >= 0) {
            uint16_t interval = g_streamCfg.interval_ms < 5 ? 5 : g_streamCfg.interval_ms;
            g_streamNextMs = now + interval;

            uint8_t payLen = g_streamCfg.payload_len;
            if (payLen < sizeof(StreamDataHeader)) payLen = sizeof(StreamDataHeader);
            if (payLen > ESPNOW_MAX_PAYLOAD)       payLen = ESPNOW_MAX_PAYLOAD;

            uint8_t payload[ESPNOW_MAX_PAYLOAD];
            StreamDataHeader sh;
            sh.idx          = g_streamIdx;
            sh.total        = g_streamCfg.count;
            sh.node_rx_rssi = espnow_rssi_tracker().lastRssi;
            sh.flags        = 0;
            memcpy(payload, &sh, sizeof(sh));
            // Fill remaining bytes with deterministic telemetry-like ASCII
            for (uint8_t i = sizeof(sh); i < payLen; ++i) {
                payload[i] = static_cast<uint8_t>('0' + ((g_streamIdx + i) % 10));
            }

            uint8_t frame[250];
            size_t n = espnow_build_frame(frame, sizeof(frame), MSG_STREAM_DATA, g_streamIdx, payload, payLen);
            if (n > 0) {
                esp_now_send(g_peerMac, frame, n);
            }

            g_streamIdx++;
            if (g_streamIdx >= g_streamCfg.count) {
                g_streamActive = false;
            }
        }
    }

    // Broadcast pairing beacon while hopping channels (1, 6, 11, then 2..13)
    // so the coffee node automatically finds the Stamp Relay regardless of router channel!
    if (!g_paired && millis() - g_lastPairReqMs >= 600) {
        static const uint8_t kScanChs[] = {6, 1, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13};
        static uint8_t scanIdx = 0;
        g_lastPairReqMs = millis();
        g_channel = kScanChs[scanIdx];
        scanIdx = (scanIdx + 1) % (sizeof(kScanChs) / sizeof(kScanChs[0]));
        espnow_apply_rf(g_channel, g_txQdbm, g_lrMode);
        sendPairReq();
    }

    delay(1);
}
