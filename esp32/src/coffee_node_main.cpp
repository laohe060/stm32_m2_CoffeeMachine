#include <Arduino.h>
#include <ArduinoJson.h>
#include <ElegantOTA.h>
#include <HTTPClient.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>

#include "config.h"
#include "espnow_link_proto.h"
#include "stm32_isp.h"

// ============================================================================
// Stage 2 Production Firmware — Coffee Machine ESP32-C3 (Unified Dual-Mode)
//
// Modes (persisted in NVS "coffee_cfg", hot-switched via UI/AI without reflash):
//   0 = LINK_MODE_ESPNOW_RELAY (default, 15.0 dBm, auto-channel scan 6,1,11,2..13)
//       - Zero router Wi-Fi association; talks to Stamp Relay via ESP-NOW
//       - STM32 UART1 25 Hz D,...*XX streaming + ACK-based commands
//       - Compact LittleFS blackbox ring buffer (/bb_<shot_id>.txt) for gap-fill
//       - Pure ESP-NOW chunked FW transfer (STM32 ISP + ESP32 self-OTA)
//   1 = LINK_MODE_DIRECT_WIFI (8.5 dBm, joins H3C-2.4G)
//       - Hosts HTTP (/api/status, /api/link_mode, /api/stm32_flash, /update) + WS :81
//       - 90-second auto-failback to ESP-NOW Relay if router is unreachable
//
// Hardware Redlines:
//   - ONLY GPIO4 (BOOT0), GPIO5 (NRST, idle INPUT), GPIO6 (TX), GPIO7 (RX)
//   - NEVER touch GPIO0/1/2/8/9/20/21; call btStop(); keep Serial1 debug-free
// ============================================================================

#ifndef FW_VERSION
#define FW_VERSION "coffee-2.0.0"
#endif

namespace {

constexpr uint8_t  ROLE_COFFEE_NODE       = 1;
constexpr uint32_t HEARTBEAT_INTERVAL_MS  = 2000;
constexpr uint32_t DEFAULT_WIFI_FAILBACK  = 90; // seconds
constexpr uint8_t  BLACKBOX_MAX_FILES     = 5;
constexpr const char* STM32_STAGE_PATH    = "/stm32_stage.bin";

Preferences g_prefs;
uint8_t     g_linkMode    = LINK_MODE_ESPNOW_RELAY;
uint8_t     g_wifiFailSec = DEFAULT_WIFI_FAILBACK;

// RF / ESP-NOW state
uint8_t     g_selfMac[6]  = {0};
uint8_t     g_peerMac[6]  = {0};
bool        g_paired      = false;
uint8_t     g_channel     = ESPNOW_DEFAULT_CHANNEL;
uint8_t     g_txQdbm      = ESPNOW_COFFEE_DEFAULT_TX_QDBM; // 15.0 dBm
uint16_t    g_txSeq       = 0;
uint32_t    g_lastPairMs  = 0;
uint32_t    g_lastHbMs    = 0;

// Direct Wi-Fi mode servers
String           g_wifiSsid;
String           g_wifiPass;
WebServer        g_http(80);
WebSocketsServer g_ws(81);
uint32_t         g_wifiDownSinceMs = 0;
bool             g_apActive        = false;

// STM32 Telemetry & UART1 state
TelemetryFrame g_tf;
String         g_uart1Line;
bool           g_uartPaused = false;
int            g_prevBrew   = 0;
uint32_t       g_shotId     = 1;
uint16_t       g_frameSeq   = 0;
bool           g_otaConfirmed = false;

// LittleFS blackbox recording for gap recovery
File           g_bbFile;
bool           g_bbRecording = false;

// Command deduplication
uint16_t       g_lastCmdId = 0xFFFF;

// ESP-NOW RX deferred flags
volatile bool  g_pendingPairAck = false;
uint8_t        g_pendingPeerMac[6] = {0};
volatile uint8_t g_pendingPeerCh = ESPNOW_DEFAULT_CHANNEL;

volatile bool  g_pendingModeSwitch = false;
SetLinkModePayload g_pendingModePayload = {};

volatile bool  g_pendingCmd = false;
uint16_t       g_pendingCmdId = 0;
uint8_t        g_pendingCmdCode = 0;
char           g_pendingCmdText[160] = {0};

volatile bool  g_pendingBbReq = false;
BlackboxReqPayload g_pendingBbPayload = {};

// Pure ESP-NOW Firmware Transfer State
struct FwRxState {
    bool     active       = false;
    uint8_t  target       = 0;
    uint32_t totalSize    = 0;
    uint32_t expectedCrc  = 0;
    uint32_t runningCrc   = 0;
    uint32_t nextOffset   = 0;
    File     file;
};
FwRxState g_fwRx;

struct FwPkt {
    uint16_t len;
    uint8_t  data[250];
};
constexpr size_t FW_Q_CAP = 8;
volatile size_t  g_fwHead = 0;
volatile size_t  g_fwTail = 0;
FwPkt            g_fwQ[FW_Q_CAP];

volatile bool g_pendingFwCommit = false;
uint8_t       g_pendingFwCommitTarget = 0;

// ----------------------------------------------------------------------------
// Config Persistence (NVS)
// ----------------------------------------------------------------------------
void loadConfig() {
    g_prefs.begin("coffee_cfg", true);
    g_linkMode    = g_prefs.getUChar("mode", LINK_MODE_ESPNOW_RELAY);
    g_wifiFailSec = g_prefs.getUChar("wfsec", DEFAULT_WIFI_FAILBACK);
    g_txQdbm      = g_prefs.getUChar("tx", ESPNOW_COFFEE_DEFAULT_TX_QDBM);
    g_channel     = g_prefs.getUChar("ch", ESPNOW_DEFAULT_CHANNEL);
    g_shotId      = g_prefs.getUInt("shotid", 1);
    if (g_prefs.getBytesLength("peer") == 6) {
        g_prefs.getBytes("peer", g_peerMac, 6);
        g_paired = espnow_mac_valid(g_peerMac);
    }
    g_prefs.end();

    // Reuse existing Wi-Fi credentials from "espresso" namespace
    g_prefs.begin("espresso", true);
    g_wifiSsid = g_prefs.getString("ssid", "");
    g_wifiPass = g_prefs.getString("pass", "");
    g_prefs.end();
}

void saveLinkMode(uint8_t mode, uint8_t failSec = DEFAULT_WIFI_FAILBACK) {
    g_prefs.begin("coffee_cfg", false);
    g_prefs.putUChar("mode", mode);
    g_prefs.putUChar("wfsec", failSec);
    g_prefs.end();
}

void savePeerAndChannel() {
    g_prefs.begin("coffee_cfg", false);
    if (g_paired) g_prefs.putBytes("peer", g_peerMac, 6);
    g_prefs.putUChar("ch", g_channel);
    g_prefs.putUChar("tx", g_txQdbm);
    g_prefs.end();
}

void bumpShotId() {
    g_shotId++;
    g_prefs.begin("coffee_cfg", false);
    g_prefs.putUInt("shotid", g_shotId);
    g_prefs.end();
}

// ----------------------------------------------------------------------------
// ESP-NOW Send Helpers
// ----------------------------------------------------------------------------
void sendEspNowFrame(uint8_t type, const void* payload, uint16_t len, bool broadcast = false) {
    if (!broadcast && !g_paired) return;
    uint8_t buf[250];
    size_t n = espnow_build_frame(buf, sizeof(buf), type, ++g_txSeq, payload, len);
    if (n > 0) {
        esp_now_send(broadcast ? ESPNOW_BROADCAST_MAC : g_peerMac, buf, n);
    }
}

void sendFwAck(uint8_t status, uint8_t target, uint32_t nextOff) {
    FwAckPayload ack;
    ack.status      = status;
    ack.target      = target;
    ack.reserved    = 0;
    ack.next_offset = nextOff;
    sendEspNowFrame(MSG_FW_ACK, &ack, sizeof(ack));
}

void sendFwProgress(uint8_t target, uint8_t pct, uint8_t done, uint8_t ok, const String& msg) {
    FwProgressPayload p;
    memset(&p, 0, sizeof(p));
    p.target = target;
    p.pct    = pct;
    p.done   = done;
    p.ok     = ok;
    strncpy(p.msg, msg.c_str(), sizeof(p.msg) - 1);
    sendEspNowFrame(MSG_FW_PROGRESS, &p, sizeof(p));
}

// ----------------------------------------------------------------------------
// STM32 Telemetry Parsing & Blackbox Recording
// ----------------------------------------------------------------------------
bool verifyXorChecksum(const String& line) {
    int star = line.lastIndexOf('*');
    if (star < 0 || star + 2 >= static_cast<int>(line.length())) return false;
    uint8_t calc = 0;
    for (int i = 0; i < star; ++i) calc ^= static_cast<uint8_t>(line[i]);
    uint8_t rx = static_cast<uint8_t>(strtoul(line.substring(star + 1).c_str(), nullptr, 16));
    return calc == rx;
}

void pruneOldBlackboxFiles() {
    if (g_shotId > BLACKBOX_MAX_FILES) {
        String oldPath = "/bb_" + String(g_shotId - BLACKBOX_MAX_FILES) + ".txt";
        if (LittleFS.exists(oldPath)) LittleFS.remove(oldPath);
    }
}

void parseAndHandleStm32Line(const String& line) {
    if (line.length() == 0) return;

    if (line.startsWith("D,") && verifyXorChecksum(line)) {
        int star = line.lastIndexOf('*');
        String body = line.substring(2, star);
        // Parse: t,p,f,rpm,trpm,v,b,s,e,va,m,tp,ef
        float vals[13] = {0};
        int idx = 0, pos = 0;
        while (idx < 13 && pos <= static_cast<int>(body.length())) {
            int comma = body.indexOf(',', pos);
            String tok = (comma < 0) ? body.substring(pos) : body.substring(pos, comma);
            vals[idx++] = tok.toFloat();
            if (comma < 0) break;
            pos = comma + 1;
        }
        if (idx >= 9) {
            g_tf.brewMs      = static_cast<uint32_t>(vals[0]);
            g_tf.press       = vals[1];
            g_tf.targetFlow  = vals[2];
            g_tf.rpm         = vals[3];
            g_tf.targetRpm   = vals[4];
            g_tf.volt        = vals[5];
            g_tf.isBrewing   = static_cast<int>(vals[6]);
            g_tf.step        = static_cast<int>(vals[7]);
            g_tf.trip        = static_cast<int>(vals[8]);
            if (idx >= 10) g_tf.voltAct     = vals[9];
            if (idx >= 11) g_tf.arbMode     = static_cast<int>(vals[10]);
            if (idx >= 12) g_tf.targetPress = vals[11];
            if (idx >= 13) g_tf.estFlow     = vals[12];
            g_tf.lastRxMs = millis();

            // Shot transition -> local LittleFS blackbox
            if (g_prevBrew == 0 && g_tf.isBrewing == 1) {
                bumpShotId();
                g_frameSeq = 0;
                pruneOldBlackboxFiles();
                g_bbFile = LittleFS.open("/bb_" + String(g_shotId) + ".txt", FILE_WRITE);
                g_bbRecording = static_cast<bool>(g_bbFile);
            }
            if (g_bbRecording && g_tf.isBrewing == 1 && g_bbFile) {
                g_bbFile.printf("%u|%s\n", g_frameSeq, line.c_str());
            }
            if (g_prevBrew == 1 && g_tf.isBrewing == 0 && g_bbRecording) {
                g_bbFile.close();
                g_bbRecording = false;
            }
            g_prevBrew = g_tf.isBrewing;

            if (g_linkMode == LINK_MODE_ESPNOW_RELAY && g_paired && !g_fwRx.active) {
                Telem25HzHeader th;
                th.shot_id        = g_shotId;
                th.frame_seq      = g_frameSeq++;
                th.scale_g_x10    = -1; // Reserved for future NimBLE coffee scale
                th.scale_flow_x10 = -1;
                uint8_t payload[ESPNOW_MAX_PAYLOAD];
                size_t maxStr = ESPNOW_MAX_PAYLOAD - sizeof(th);
                size_t sLen   = line.length() < maxStr ? line.length() : maxStr;
                memcpy(payload, &th, sizeof(th));
                memcpy(payload + sizeof(th), line.c_str(), sLen);
                sendEspNowFrame(MSG_TELEM_25HZ, payload, static_cast<uint16_t>(sizeof(th) + sLen));
            } else if (g_linkMode == LINK_MODE_DIRECT_WIFI) {
                JsonDocument doc;
                doc["t"] = g_tf.brewMs;
                doc["p"] = serialized(String(g_tf.press, 2));
                doc["f"] = serialized(String(g_tf.targetFlow, 2));
                doc["rpm"] = serialized(String(g_tf.rpm, 0));
                doc["trpm"] = serialized(String(g_tf.targetRpm, 0));
                doc["v"] = serialized(String(g_tf.volt, 2));
                doc["va"] = serialized(String(g_tf.voltAct, 2));
                doc["b"] = g_tf.isBrewing;
                doc["s"] = g_tf.step;
                doc["e"] = g_tf.trip;
                doc["m"] = g_tf.arbMode;
                doc["tp"] = serialized(String(g_tf.targetPress, 2));
                doc["ef"] = serialized(String(g_tf.estFlow, 2));
                String out;
                serializeJson(doc, out);
                g_ws.broadcastTXT(out);
            }
        }
        return;
    }

    // Forward non-telemetry lines (ST:, OK:, EV:, ERR:) to NAS
    if (g_linkMode == LINK_MODE_ESPNOW_RELAY && g_paired && !g_fwRx.active) {
        size_t sLen = line.length() < ESPNOW_MAX_PAYLOAD ? line.length() : ESPNOW_MAX_PAYLOAD;
        sendEspNowFrame(MSG_STM32_LINE, line.c_str(), static_cast<uint16_t>(sLen));
    } else if (g_linkMode == LINK_MODE_DIRECT_WIFI) {
        JsonDocument doc;
        doc["type"] = "info";
        doc["msg"]  = "STM32: " + line;
        String out;
        serializeJson(doc, out);
        g_ws.broadcastTXT(out);
    }
}

void sendBlackboxFrames(uint32_t shotId, uint16_t startSeq, uint16_t count) {
    String path = "/bb_" + String(shotId) + ".txt";
    if (!LittleFS.exists(path)) {
        BlackboxDataHeader h{shotId, startSeq, 1, 0};
        sendEspNowFrame(MSG_BLACKBOX_DATA, &h, sizeof(h));
        return;
    }
    File f = LittleFS.open(path, FILE_READ);
    if (!f) return;

    uint16_t sent = 0;
    uint16_t endSeq = startSeq + (count == 0 ? 50 : count);
    while (f.available() && sent < count) {
        String row = f.readStringUntil('\n');
        int sep = row.indexOf('|');
        if (sep <= 0) continue;
        uint16_t seq = static_cast<uint16_t>(row.substring(0, sep).toInt());
        if (seq < startSeq) continue;
        if (seq >= endSeq) break;
        String dline = row.substring(sep + 1);
        dline.trim();
        BlackboxDataHeader h{shotId, seq, 0, 0};
        uint8_t pay[ESPNOW_MAX_PAYLOAD];
        size_t maxL = ESPNOW_MAX_PAYLOAD - sizeof(h);
        size_t sl   = dline.length() < maxL ? dline.length() : maxL;
        memcpy(pay, &h, sizeof(h));
        memcpy(pay + sizeof(h), dline.c_str(), sl);
        sendEspNowFrame(MSG_BLACKBOX_DATA, pay, static_cast<uint16_t>(sizeof(h) + sl));
        sent++;
        delay(8);
    }
    f.close();
    BlackboxDataHeader done{shotId, static_cast<uint16_t>(startSeq + sent), 1, 0};
    sendEspNowFrame(MSG_BLACKBOX_DATA, &done, sizeof(done));
}

// ----------------------------------------------------------------------------
// ESP-NOW Receive Callback
// ----------------------------------------------------------------------------
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
    EspNowFrameHeader hdr;
    const uint8_t* payload = nullptr;
    if (!espnow_parse_frame(data, static_cast<size_t>(len), hdr, payload)) return;

    if (!g_paired && hdr.type != MSG_PAIR_ACK) {
        memcpy(g_pendingPeerMac, mac, 6);
        g_pendingPeerCh  = g_channel;
        g_pendingPairAck = true;
    }

    switch (hdr.type) {
        case MSG_PAIR_ACK: {
            if (hdr.len == sizeof(PairPayload)) {
                PairPayload pp;
                memcpy(&pp, payload, sizeof(pp));
                memcpy(g_pendingPeerMac, mac, 6);
                g_pendingPeerCh  = pp.channel;
                g_pendingPairAck = true;
            }
            break;
        }
        case MSG_SET_LINK_MODE: {
            if (hdr.len == sizeof(SetLinkModePayload)) {
                memcpy(&g_pendingModePayload, payload, sizeof(SetLinkModePayload));
                g_pendingModeSwitch = true;
            }
            break;
        }
        case MSG_CMD_REQ: {
            if (hdr.len >= sizeof(CmdReqHeader)) {
                CmdReqHeader ch;
                memcpy(&ch, payload, sizeof(ch));
                g_pendingCmdId   = ch.cmd_id;
                g_pendingCmdCode = ch.code;
                size_t textLen   = hdr.len - sizeof(ch);
                if (textLen >= sizeof(g_pendingCmdText)) textLen = sizeof(g_pendingCmdText) - 1;
                if (textLen > 0) memcpy(g_pendingCmdText, payload + sizeof(ch), textLen);
                g_pendingCmdText[textLen] = '\0';
                g_pendingCmd = true;
            }
            break;
        }
        case MSG_BLACKBOX_REQ: {
            if (hdr.len == sizeof(BlackboxReqPayload)) {
                memcpy(&g_pendingBbPayload, payload, sizeof(BlackboxReqPayload));
                g_pendingBbReq = true;
            }
            break;
        }
        case MSG_FW_BEGIN:
        case MSG_FW_CHUNK: {
            size_t next = (g_fwHead + 1) % FW_Q_CAP;
            if (next != g_fwTail && len <= 250) {
                g_fwQ[g_fwHead].len = static_cast<uint16_t>(len);
                memcpy(g_fwQ[g_fwHead].data, data, static_cast<size_t>(len));
                g_fwHead = next;
            }
            break;
        }
        case MSG_FW_COMMIT: {
            g_pendingFwCommitTarget = hdr.len >= 1 ? payload[0] : 0;
            g_pendingFwCommit = true;
            break;
        }
        case MSG_RECOVERY_WIFI: {
            g_pendingModePayload.target_mode    = LINK_MODE_DIRECT_WIFI;
            g_pendingModePayload.wifi_timeout_s = DEFAULT_WIFI_FAILBACK;
            g_pendingModeSwitch = true;
            break;
        }
        default:
            break;
    }
}

void processFwFrame(const uint8_t* raw, size_t rawLen) {
    EspNowFrameHeader hdr;
    const uint8_t* payload = nullptr;
    if (!espnow_parse_frame(raw, rawLen, hdr, payload)) return;

    if (hdr.type == MSG_FW_BEGIN && hdr.len == sizeof(FwBeginPayload)) {
        FwBeginPayload fb;
        memcpy(&fb, payload, sizeof(fb));
        if (g_fwRx.file) g_fwRx.file.close();
        if (fb.target == FW_TARGET_ESP32_OTA) Update.abort();

        g_fwRx.active      = false;
        g_fwRx.target      = fb.target;
        g_fwRx.totalSize   = fb.total_size;
        g_fwRx.expectedCrc = fb.crc32;
        g_fwRx.runningCrc  = 0;
        g_fwRx.nextOffset  = 0;

        if (fb.target == FW_TARGET_STM32_ISP) {
            String err;
            if (!stm32IspCheckSafety(g_tf, err)) {
                sendFwAck(2, fb.target, 0);
                sendFwProgress(fb.target, 255, 1, 0, err);
                return;
            }
            LittleFS.remove(STM32_STAGE_PATH);
            g_fwRx.file = LittleFS.open(STM32_STAGE_PATH, FILE_WRITE);
            if (!g_fwRx.file) {
                sendFwAck(2, fb.target, 0);
                return;
            }
        } else {
            if (!Update.begin(fb.total_size)) {
                sendFwAck(2, fb.target, 0);
                return;
            }
        }
        g_fwRx.active = true;
        sendFwAck(0, fb.target, 0);
        return;
    }

    if (hdr.type == MSG_FW_CHUNK && g_fwRx.active && hdr.len >= sizeof(FwChunkHeader)) {
        FwChunkHeader ch;
        memcpy(&ch, payload, sizeof(ch));
        const uint8_t* bytes = payload + sizeof(ch);
        if (ch.len > hdr.len - sizeof(ch)) return;

        if (ch.offset != g_fwRx.nextOffset) {
            sendFwAck(1, g_fwRx.target, g_fwRx.nextOffset); // Request retry from exact offset
            return;
        }
        if (g_fwRx.target == FW_TARGET_STM32_ISP) {
            if (g_fwRx.file.write(bytes, ch.len) != ch.len) {
                sendFwAck(2, g_fwRx.target, g_fwRx.nextOffset);
                g_fwRx.active = false;
                g_fwRx.file.close();
                return;
            }
        } else {
            if (Update.write(const_cast<uint8_t*>(bytes), ch.len) != ch.len) {
                sendFwAck(2, g_fwRx.target, g_fwRx.nextOffset);
                g_fwRx.active = false;
                Update.abort();
                return;
            }
        }
        g_fwRx.runningCrc = espnow_crc32_update(g_fwRx.runningCrc, bytes, ch.len);
        g_fwRx.nextOffset += ch.len;
        sendFwAck(0, g_fwRx.target, g_fwRx.nextOffset);
    }
}

void commitFirmwareUpdate() {
    if (!g_fwRx.active) {
        sendFwAck(2, g_pendingFwCommitTarget, 0);
        return;
    }
    const uint8_t target = g_fwRx.target;
    const bool sizeOk    = (g_fwRx.nextOffset == g_fwRx.totalSize);
    const bool crcOk     = (g_fwRx.runningCrc == g_fwRx.expectedCrc);

    if (g_fwRx.file) g_fwRx.file.close();
    g_fwRx.active = false;

    if (!sizeOk || !crcOk) {
        if (target == FW_TARGET_ESP32_OTA) Update.abort();
        else LittleFS.remove(STM32_STAGE_PATH);
        sendFwAck(2, target, g_fwRx.nextOffset);
        sendFwProgress(target, 255, 1, 0, sizeOk ? "CRC32 mismatch" : "Size mismatch");
        return;
    }

    if (target == FW_TARGET_ESP32_OTA) {
        if (Update.end(true)) {
            sendFwAck(3, target, g_fwRx.totalSize);
            sendFwProgress(target, 100, 1, 1, "ESP32 OTA OK, rebooting");
            delay(300);
            ESP.restart();
        } else {
            sendFwAck(2, target, g_fwRx.nextOffset);
            sendFwProgress(target, 255, 1, 0, "Update.end failed");
        }
    } else {
        sendFwAck(3, target, g_fwRx.totalSize);
        g_uartPaused = true;
        IspResult res = stm32IspFlashFromFile(
            STM32_STAGE_PATH, g_fwRx.totalSize, g_tf,
            [](int pct, const String& msg) {
                sendFwProgress(FW_TARGET_STM32_ISP, static_cast<uint8_t>(pct), 0, 1, msg);
            },
            true);
        g_uartPaused = false;
        sendFwProgress(FW_TARGET_STM32_ISP, res.ok ? 100 : 255, 1, res.ok ? 1 : 0, res.message);
    }
}

void sendHeartbeat() {
    HeartbeatPayload hb;
    memset(&hb, 0, sizeof(hb));
    hb.role         = ROLE_COFFEE_NODE;
    hb.link_mode    = g_linkMode;
    hb.channel      = g_channel;
    hb.tx_qdbm      = g_txQdbm;
    hb.rx_rssi      = espnow_rssi_tracker().lastRssi;
    hb.stm32_online = (g_tf.lastRxMs > 0 && millis() - g_tf.lastRxMs < 2000) ? 1 : 0;
    hb.is_brewing   = g_tf.isBrewing ? 1 : 0;
    hb.paired       = g_paired ? 1 : 0;
    hb.uptime_s     = millis() / 1000;
    hb.free_heap    = ESP.getFreeHeap();
    strncpy(hb.fw_ver, FW_VERSION, sizeof(hb.fw_ver) - 1);
    sendEspNowFrame(MSG_HEARTBEAT, &hb, sizeof(hb));
}

void sendPairReq() {
    PairPayload pp;
    pp.role    = ROLE_COFFEE_NODE;
    pp.channel = g_channel;
    pp.lr_mode = 0;
    pp.tx_qdbm = g_txQdbm;
    memcpy(pp.mac, g_selfMac, 6);
    sendEspNowFrame(MSG_PAIR_REQ, &pp, sizeof(pp), true);
}

// ----------------------------------------------------------------------------
// Mode 0 Initialization: ESP-NOW Relay
// ----------------------------------------------------------------------------
void initEspNowMode() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, false);
    delay(100);
    esp_wifi_start();
    esp_wifi_get_mac(WIFI_IF_STA, g_selfMac);
    espnow_install_rssi_sniffer();
    espnow_apply_rf(g_channel, g_txQdbm, false);

    if (esp_now_init() != ESP_OK) {
        delay(1000);
        ESP.restart();
    }
    esp_now_register_recv_cb(onEspNowRecv);
    espnow_ensure_peer(ESPNOW_BROADCAST_MAC);
    if (g_paired) espnow_ensure_peer(g_peerMac);
}

// ----------------------------------------------------------------------------
// Mode 1 Initialization: Direct Wi-Fi (8.5 dBm + 90s auto-failback to ESP-NOW)
// ----------------------------------------------------------------------------
void sendCors() {
    g_http.sendHeader("Access-Control-Allow-Origin", "*");
    g_http.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    g_http.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void initDirectWifiMode() {
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_STA);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(WIFI_DIRECT_DEFAULT_TX_QDBM); // 8.5 dBm safe default

    if (g_wifiSsid.length() > 0) {
        WiFi.begin(g_wifiSsid.c_str(), g_wifiPass.c_str());
        uint32_t t0 = millis();
        while (millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) {
            if (WiFi.status() == WL_CONNECTED) break;
            delay(200);
        }
    }
    if (WiFi.status() != WL_CONNECTED) {
        g_wifiDownSinceMs = millis();
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP(AP_FALLBACK_SSID, AP_FALLBACK_PASS);
        g_apActive = true;
    }

    g_http.on("/", HTTP_GET, []() {
        String ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
        String html = "<h2>Coffee Machine ESP32-C3 (Direct Wi-Fi Mode)</h2>"
                      "<p>IP: " + ip + " | FW: " FW_VERSION "</p>"
                      "<p><a href='/update'>Open ElegantOTA (/update)</a></p>"
                      "<form method='POST' action='/api/link_mode?mode=espnow_relay'>"
                      "<button type='submit'>Switch back to ESP-NOW Relay Mode</button></form>";
        g_http.send(200, "text/html", html);
    });
    g_http.on("/api/status", HTTP_GET, []() {
        sendCors();
        JsonDocument doc;
        doc["fw"]           = FW_VERSION;
        doc["link_mode"]    = "direct_wifi";
        doc["wifi"]         = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
        doc["ip"]           = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
        doc["rssi"]         = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : -127;
        doc["p"]            = g_tf.press;
        doc["b"]            = g_tf.isBrewing;
        doc["stm32_online"] = (g_tf.lastRxMs > 0 && millis() - g_tf.lastRxMs < 2000) ? 1 : 0;
        String out;
        serializeJson(doc, out);
        g_http.send(200, "application/json", out);
    });
    g_http.on("/api/link_mode", HTTP_OPTIONS, []() { sendCors(); g_http.send(204); });
    g_http.on("/api/link_mode", HTTP_POST, []() {
        sendCors();
        String mode = g_http.arg("mode");
        if (mode.length() == 0 && g_http.hasArg("plain")) {
            JsonDocument d;
            if (!deserializeJson(d, g_http.arg("plain"))) mode = d["mode"] | "";
        }
        uint8_t target = (mode == "direct_wifi" || mode == "1") ? LINK_MODE_DIRECT_WIFI : LINK_MODE_ESPNOW_RELAY;
        saveLinkMode(target, g_wifiFailSec);
        g_http.send(200, "application/json",
                    String("{\"ok\":true,\"target\":\"") + (target == 0 ? "espnow_relay" : "direct_wifi") + "\",\"rebooting\":true}");
        delay(350);
        ESP.restart();
    });
    g_http.on("/api/stm32_flash", HTTP_POST, []() {
        sendCors();
        String url = g_http.arg("url");
        if (url.length() == 0 && g_http.hasArg("plain")) {
            JsonDocument d;
            if (!deserializeJson(d, g_http.arg("plain"))) url = d["url"] | "";
        }
        if (url.length() == 0) {
            g_http.send(400, "application/json", "{\"ok\":false,\"msg\":\"Missing url\"}");
            return;
        }
        g_uartPaused = true;
        IspResult res = stm32IspFlashFromUrl(url, g_tf, nullptr);
        g_uartPaused = false;
        JsonDocument resp;
        resp["ok"]    = res.ok;
        resp["msg"]   = res.message;
        resp["bytes"] = res.bytesFlashed;
        String out;
        serializeJson(resp, out);
        g_http.send(res.ok ? 200 : 500, "application/json", out);
    });
    g_http.on("/api/cmd", HTTP_POST, []() {
        sendCors();
        String c = g_http.arg("cmd");
        if (c.length() == 0 && g_http.hasArg("plain")) {
            JsonDocument d;
            if (!deserializeJson(d, g_http.arg("plain"))) c = d["cmd"] | "";
        }
        if (c.length() > 0 && !g_uartPaused) {
            Serial1.print(c);
            Serial1.print("\r\n");
            g_http.send(200, "application/json", "{\"ok\":true}");
        } else {
            g_http.send(400, "application/json", "{\"ok\":false}");
        }
    });

    ElegantOTA.begin(&g_http);
    g_http.begin();
    g_ws.begin();
}

} // namespace

void setup() {
    btStop();
    pinMode(PIN_STM32_BOOT0, OUTPUT);
    digitalWrite(PIN_STM32_BOOT0, LOW);
    pinMode(PIN_STM32_NRST, INPUT); // Idle high-Z

    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, PIN_UART1_RX, PIN_UART1_TX);
    LittleFS.begin(true);

    loadConfig();
    if (g_linkMode == LINK_MODE_DIRECT_WIFI) {
        initDirectWifiMode();
    } else {
        initEspNowMode();
    }
}

void loop() {
    if (!g_otaConfirmed && millis() > 3000) {
        esp_ota_mark_app_valid_cancel_rollback();
        g_otaConfirmed = true;
    }

    // Read STM32 UART1 lines
    if (!g_uartPaused) {
        while (Serial1.available()) {
            char c = static_cast<char>(Serial1.read());
            if (c == '\r') continue;
            if (c == '\n') {
                parseAndHandleStm32Line(g_uart1Line);
                g_uart1Line = "";
            } else if (g_uart1Line.length() < 220) {
                g_uart1Line += c;
            }
        }
    }

    if (g_linkMode == LINK_MODE_DIRECT_WIFI) {
        g_http.handleClient();
        ElegantOTA.loop();
        g_ws.loop();

        // 90-second auto-failback to ESP-NOW Relay if router stays unreachable
        if (WiFi.status() == WL_CONNECTED) {
            g_wifiDownSinceMs = 0;
        } else {
            if (g_wifiDownSinceMs == 0) g_wifiDownSinceMs = millis();
            if (millis() - g_wifiDownSinceMs > static_cast<uint32_t>(g_wifiFailSec) * 1000UL) {
                saveLinkMode(LINK_MODE_ESPNOW_RELAY, g_wifiFailSec);
                ESP.restart();
            }
        }
        delay(1);
        return;
    }

    // ---- ESP-NOW Relay Mode ----
    if (g_pendingPairAck) {
        g_pendingPairAck = false;
        memcpy(g_peerMac, g_pendingPeerMac, 6);
        g_paired = espnow_mac_valid(g_peerMac);
        if (g_paired) {
            if (g_pendingPeerCh >= 1 && g_pendingPeerCh <= 13) g_channel = g_pendingPeerCh;
            espnow_apply_rf(g_channel, g_txQdbm, false);
            espnow_ensure_peer(g_peerMac);
            savePeerAndChannel();
        }
    }

    if (g_pendingModeSwitch) {
        g_pendingModeSwitch = false;
        uint8_t tgt = g_pendingModePayload.target_mode == LINK_MODE_DIRECT_WIFI
                          ? LINK_MODE_DIRECT_WIFI : LINK_MODE_ESPNOW_RELAY;
        uint8_t fsec = g_pendingModePayload.wifi_timeout_s > 0
                           ? g_pendingModePayload.wifi_timeout_s : DEFAULT_WIFI_FAILBACK;
        sendEspNowFrame(MSG_SET_LINK_ACK, &tgt, 1);
        delay(50);
        saveLinkMode(tgt, fsec);
        ESP.restart();
    }

    if (g_pendingCmd) {
        g_pendingCmd = false;
        CmdAckHeader ack{g_pendingCmdId, 0, 0};
        if (g_pendingCmdId != g_lastCmdId) {
            g_lastCmdId = g_pendingCmdId;
            if (g_pendingCmdCode == CMD_STM32_RAW && !g_uartPaused) {
                Serial1.print(g_pendingCmdText);
                Serial1.print("\r\n");
            } else if (g_pendingCmdCode == CMD_REBOOT) {
                sendEspNowFrame(MSG_CMD_ACK, &ack, sizeof(ack));
                delay(40);
                ESP.restart();
            }
        }
        sendEspNowFrame(MSG_CMD_ACK, &ack, sizeof(ack));
    }

    if (g_pendingBbReq) {
        g_pendingBbReq = false;
        sendBlackboxFrames(g_pendingBbPayload.shot_id, g_pendingBbPayload.start_seq, g_pendingBbPayload.count);
    }

    while (g_fwTail != g_fwHead) {
        FwPkt& pkt = g_fwQ[g_fwTail];
        processFwFrame(pkt.data, pkt.len);
        g_fwTail = (g_fwTail + 1) % FW_Q_CAP;
    }

    if (g_pendingFwCommit) {
        g_pendingFwCommit = false;
        commitFirmwareUpdate();
    }

    // Auto-scan channels when unpaired
    if (!g_paired && millis() - g_lastPairMs >= 600) {
        static const uint8_t kScanChs[] = {6, 1, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13};
        static uint8_t idx = 0;
        g_lastPairMs = millis();
        g_channel    = kScanChs[idx];
        idx          = (idx + 1) % (sizeof(kScanChs) / sizeof(kScanChs[0]));
        espnow_apply_rf(g_channel, g_txQdbm, false);
        sendPairReq();
    }

    if (g_paired && !g_fwRx.active && millis() - g_lastHbMs >= HEARTBEAT_INTERVAL_MS) {
        g_lastHbMs = millis();
        sendHeartbeat();
    }

    delay(1);
}
