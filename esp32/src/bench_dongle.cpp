#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>
#include <algorithm>
#include <vector>

#include "espnow_link_proto.h"

// ============================================================================
// Stage 1 Benchmark Firmware — Stamp ESP32-C3 USB-CDC Dongle (Zero GPIOs)
// Plugs directly into Armbian NAS via USB-A -> USB-C (/dev/ttyACM0)
// Commands over USB-CDC (newline-terminated):
//   INFO
//   PAIR
//   UNPAIR
//   PING [count=200] [interval_ms=40]
//   STREAM [count=500] [interval_ms=40] [payload_len=90]
//   SET_RF <ch:1..13> <tx_dbm:2..19.5> <lr:0|1>
//   LOCAL_RF <ch:1..13> <tx_dbm:2..19.5> <lr:0|1>
//   RECOVERY
// ============================================================================

namespace {

constexpr uint8_t ROLE_NAS_DONGLE = 2;

Preferences g_prefs;
uint8_t     g_selfMac[6] = {0};
uint8_t     g_peerMac[6] = {0};
bool        g_paired     = false;

uint8_t     g_channel    = ESPNOW_DEFAULT_CHANNEL;
uint8_t     g_txQdbm     = ESPNOW_DEFAULT_TX_QDBM;
bool        g_lrMode     = ESPNOW_DEFAULT_LR_MODE;
uint16_t    g_txSeq      = 0;

bool        g_otaConfirmed = false;
String      g_cliLine;

// Pairing callback state
volatile bool g_gotPairReq     = false;
uint8_t       g_pairReqMac[6]  = {0};

// Ping/Pong state
volatile bool     g_gotPong          = false;
volatile uint16_t g_pongSeq          = 0;
PongPayload       g_pongPayload      = {};
volatile int8_t   g_pongDongleRssi   = -127;
volatile uint32_t g_pongRxUs         = 0;

// RF switch ACK state
volatile bool     g_gotRfAck         = false;
volatile uint16_t g_rfAckSeq         = 0;

// Recovery ACK state
volatile bool     g_gotRecoveryAck   = false;

// Stream receive stats
volatile bool     g_streamListening   = false;
volatile uint32_t g_streamRxCount     = 0;
volatile uint32_t g_streamOutOfOrder  = 0;
volatile uint32_t g_streamMaxGap      = 0;
volatile int32_t  g_streamLastIdx     = -1;
volatile int32_t  g_streamDongleRssiSum = 0;
volatile int32_t  g_streamNodeRssiSum   = 0;
volatile uint32_t g_streamLastRxMs    = 0;

void loadConfig() {
    g_prefs.begin("espnow_cfg", true);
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
    g_prefs.begin("espnow_cfg", false);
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
                g_streamRxCount = g_streamRxCount + 1;
                g_streamDongleRssiSum = g_streamDongleRssiSum + rssi;
                g_streamNodeRssiSum   = g_streamNodeRssiSum + sh.node_rx_rssi;
                g_streamLastRxMs = millis();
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

void printInfo() {
    char selfStr[18], peerStr[18];
    espnow_mac_to_str(g_selfMac, selfStr);
    espnow_mac_to_str(g_peerMac, peerStr);
    Serial.printf("{\"type\":\"info\",\"role\":\"bench_dongle\",\"mac\":\"%s\",\"paired\":%u,\"peer\":\"%s\","
                  "\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":%u,\"last_rssi\":%d}\n",
                  selfStr, g_paired ? 1 : 0, peerStr,
                  g_channel, g_txQdbm / 4.0f, g_lrMode ? 1 : 0,
                  static_cast<int>(espnow_rssi_tracker().lastRssi));
}

void replyPairAck(const uint8_t targetMac[6]) {
    memcpy(g_peerMac, targetMac, 6);
    g_paired = true;
    espnow_ensure_peer(g_peerMac);
    saveConfig();

    PairPayload pp;
    pp.role    = ROLE_NAS_DONGLE;
    pp.channel = g_channel;
    pp.lr_mode = g_lrMode ? 1 : 0;
    pp.tx_qdbm = g_txQdbm;
    memcpy(pp.mac, g_selfMac, 6);

    uint8_t buf[64];
    size_t n = espnow_build_frame(buf, sizeof(buf), MSG_PAIR_ACK, ++g_txSeq, &pp, sizeof(pp));
    if (n > 0) {
        esp_now_send(g_peerMac, buf, n);
    }

    char peerStr[18];
    espnow_mac_to_str(g_peerMac, peerStr);
    Serial.printf("{\"type\":\"paired\",\"peer\":\"%s\",\"ch\":%u,\"lr\":%u}\n",
                  peerStr, g_channel, g_lrMode ? 1 : 0);
}

void runPingBench(uint16_t count, uint16_t intervalMs) {
    if (!g_paired) {
        Serial.println("{\"type\":\"err\",\"msg\":\"not_paired\"}");
        return;
    }
    if (count == 0) count = 200;
    if (count > 1000) count = 1000;
    if (intervalMs < 10) intervalMs = 10;

    std::vector<float> rtts;
    rtts.reserve(count);

    uint32_t recvCnt = 0;
    uint32_t consecLoss = 0;
    uint32_t maxConsecLoss = 0;
    int32_t  dongleRssiSum = 0;
    int32_t  nodeRssiSum   = 0;

    for (uint16_t i = 0; i < count; ++i) {
        uint16_t seq = ++g_txSeq;
        PingPayload pp;
        pp.tx_us    = micros();
        pp.channel  = g_channel;
        pp.tx_qdbm  = g_txQdbm;
        pp.lr_mode  = g_lrMode ? 1 : 0;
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

        // Maintain target cadence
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
    float dRssi = recvCnt > 0 ? static_cast<float>(dongleRssiSum) / recvCnt : -127.0f;
    float nRssi = recvCnt > 0 ? static_cast<float>(nodeRssiSum) / recvCnt : -127.0f;

    Serial.printf("{\"type\":\"ping_done\",\"sent\":%u,\"recv\":%lu,\"loss_pct\":%.2f,"
                  "\"max_consec_loss\":%lu,\"rtt_min_ms\":%.2f,\"rtt_med_ms\":%.2f,"
                  "\"rtt_p95_ms\":%.2f,\"rtt_max_ms\":%.2f,\"dongle_rssi\":%.1f,"
                  "\"node_rssi\":%.1f,\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":%u}\n",
                  count, static_cast<unsigned long>(recvCnt), lossPct,
                  static_cast<unsigned long>(maxConsecLoss),
                  rttMin, rttMed, rttP95, rttMax, dRssi, nRssi,
                  g_channel, g_txQdbm / 4.0f, g_lrMode ? 1 : 0);
}

void runStreamBench(uint16_t count, uint16_t intervalMs, uint8_t payloadLen) {
    if (!g_paired) {
        Serial.println("{\"type\":\"err\",\"msg\":\"not_paired\"}");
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

    uint32_t rx = g_streamRxCount;
    float lossPct = 100.0f * static_cast<float>(count > rx ? (count - rx) : 0) / static_cast<float>(count);
    float dRssi = rx > 0 ? static_cast<float>(g_streamDongleRssiSum) / rx : -127.0f;
    float nRssi = rx > 0 ? static_cast<float>(g_streamNodeRssiSum) / rx : -127.0f;

    Serial.printf("{\"type\":\"stream_done\",\"expected\":%u,\"recv\":%lu,\"loss_pct\":%.2f,"
                  "\"max_gap\":%lu,\"ooo\":%lu,\"payload_len\":%u,\"interval_ms\":%u,"
                  "\"dongle_rssi\":%.1f,\"node_rssi\":%.1f,\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":%u}\n",
                  count, static_cast<unsigned long>(rx), lossPct,
                  static_cast<unsigned long>(g_streamMaxGap),
                  static_cast<unsigned long>(g_streamOutOfOrder),
                  payloadLen, intervalMs, dRssi, nRssi,
                  g_channel, g_txQdbm / 4.0f, g_lrMode ? 1 : 0);
}

void runSetRf(uint8_t ch, float txDbm, bool lr, bool remoteSync) {
    uint8_t qdbm = static_cast<uint8_t>(constrain(static_cast<int>(txDbm * 4.0f + 0.5f), 8, 78));
    if (ch < 1 || ch > 13) ch = ESPNOW_DEFAULT_CHANNEL;

    if (remoteSync) {
        if (!g_paired) {
            Serial.println("{\"type\":\"err\",\"msg\":\"not_paired\"}");
            return;
        }
        SetRfPayload rf;
        rf.channel  = ch;
        rf.tx_qdbm  = qdbm;
        rf.lr_mode  = lr ? 1 : 0;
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
            Serial.println("{\"type\":\"err\",\"msg\":\"set_rf_no_ack\"}");
            return;
        }
        delay(60); // Let coffee node finish switching
    }

    g_channel = ch;
    g_txQdbm  = qdbm;
    g_lrMode  = lr;
    espnow_apply_rf(g_channel, g_txQdbm, g_lrMode);
    saveConfig();
    Serial.printf("{\"type\":\"rf_ok\",\"ch\":%u,\"tx_dbm\":%.2f,\"lr\":%u,\"remote\":%u}\n",
                  g_channel, g_txQdbm / 4.0f, g_lrMode ? 1 : 0, remoteSync ? 1 : 0);
}

void runRecovery() {
    if (!g_paired) {
        Serial.println("{\"type\":\"err\",\"msg\":\"not_paired\"}");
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
    Serial.printf("{\"type\":\"recovery\",\"acked\":%u}\n", g_gotRecoveryAck ? 1 : 0);
}

void handleCliLine(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("INFO")) {
        printInfo();
    } else if (line.equalsIgnoreCase("UNPAIR")) {
        memset(g_peerMac, 0, 6);
        g_paired = false;
        saveConfig();
        Serial.println("{\"type\":\"unpaired\"}");
    } else if (line.equalsIgnoreCase("PAIR")) {
        memset(g_peerMac, 0, 6);
        g_paired = false;
        saveConfig();
        Serial.println("{\"type\":\"pairing_wait\"}");
    } else if (line.startsWith("PING") || line.startsWith("ping")) {
        int cnt = 200, iv = 40;
        sscanf(line.c_str() + 4, "%d %d", &cnt, &iv);
        runPingBench(static_cast<uint16_t>(cnt), static_cast<uint16_t>(iv));
    } else if (line.startsWith("STREAM") || line.startsWith("stream")) {
        int cnt = 500, iv = 40, plen = 90;
        sscanf(line.c_str() + 6, "%d %d %d", &cnt, &iv, &plen);
        runStreamBench(static_cast<uint16_t>(cnt), static_cast<uint16_t>(iv), static_cast<uint8_t>(plen));
    } else if (line.startsWith("SET_RF") || line.startsWith("set_rf")) {
        int ch = 6, lr = 1;
        float tx = 15.0f;
        if (sscanf(line.c_str() + 6, "%d %f %d", &ch, &tx, &lr) >= 1) {
            runSetRf(static_cast<uint8_t>(ch), tx, lr != 0, true);
        } else {
            Serial.println("{\"type\":\"err\",\"msg\":\"usage: SET_RF <ch> <tx_dbm> <lr:0|1>\"}");
        }
    } else if (line.startsWith("LOCAL_RF") || line.startsWith("local_rf")) {
        int ch = 6, lr = 1;
        float tx = 15.0f;
        if (sscanf(line.c_str() + 8, "%d %f %d", &ch, &tx, &lr) >= 1) {
            runSetRf(static_cast<uint8_t>(ch), tx, lr != 0, false);
        } else {
            Serial.println("{\"type\":\"err\",\"msg\":\"usage: LOCAL_RF <ch> <tx_dbm> <lr:0|1>\"}");
        }
    } else if (line.equalsIgnoreCase("RECOVERY")) {
        runRecovery();
    } else {
        Serial.println("{\"type\":\"err\",\"msg\":\"unknown_cmd\"}");
    }
}

} // namespace

void setup() {
    btStop();
    Serial.begin(115200);
    delay(200);

    loadConfig();
    initEspNow();
    printInfo();
}

void loop() {
    if (!g_otaConfirmed && millis() > 3000) {
        esp_ota_mark_app_valid_cancel_rollback();
        g_otaConfirmed = true;
    }

    if (g_gotPairReq) {
        g_gotPairReq = false;
        // Accept pairing automatically if unpaired or matching peer re-requests
        if (!g_paired || memcmp(g_pairReqMac, g_peerMac, 6) == 0) {
            replyPairAck(g_pairReqMac);
        }
    }

    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            handleCliLine(g_cliLine);
            g_cliLine = "";
        } else if (g_cliLine.length() < 128) {
            g_cliLine += c;
        }
    }

    delay(1);
}
