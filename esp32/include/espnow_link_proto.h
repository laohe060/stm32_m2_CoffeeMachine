#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// Unified ESP-NOW LR Binary Frame Protocol (Stage 1 Bench & Stage 2 Production)
// ============================================================================

constexpr uint8_t  ESPNOW_MAGIC_0                = 0xA5;
constexpr uint8_t  ESPNOW_MAGIC_1                = 0x5A;
constexpr uint8_t  ESPNOW_PROTO_VER              = 1;
constexpr uint8_t  ESPNOW_DEFAULT_CHANNEL        = 6;     // Main router H3C-2.4G actual ch 6
constexpr uint8_t  ESPNOW_DEFAULT_TX_QDBM        = 60;    // 15.0 dBm (unit: 0.25 dBm)
constexpr uint8_t  ESPNOW_COFFEE_DEFAULT_TX_QDBM = 60;    // 15.0 dBm (uplink -73.9 dBm, 0% loss)
constexpr uint8_t  ESPNOW_RELAY_DEFAULT_TX_QDBM  = 60;    // 15.0 dBm (reliable Wi-Fi + ESP-NOW; auto-fallback down to 8.5)
constexpr uint8_t  WIFI_DIRECT_DEFAULT_TX_QDBM   = 34;    // 8.5 dBm (stable direct router Wi-Fi)
constexpr bool     ESPNOW_DEFAULT_LR_MODE        = false; // Standard 11b/g/n for Wi-Fi+ESP-NOW relay
constexpr uint16_t ESPNOW_MAX_PAYLOAD            = 232;   // 8B hdr + 232B + 2B CRC = 242B <= 250B

constexpr uint8_t ESPNOW_BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum EspNowLinkMode : uint8_t {
    LINK_MODE_ESPNOW_RELAY = 0,
    LINK_MODE_DIRECT_WIFI  = 1,
};

enum EspNowMsgType : uint8_t {
    // Pairing & Discovery
    MSG_PAIR_REQ       = 0x01,
    MSG_PAIR_ACK       = 0x02,
    MSG_HEARTBEAT      = 0x03,

    // Stage 1 Link Benchmark
    MSG_PING           = 0x10,
    MSG_PONG           = 0x11,
    MSG_STREAM_START   = 0x12,
    MSG_STREAM_DATA    = 0x13,
    MSG_SET_RF         = 0x14,
    MSG_SET_RF_ACK     = 0x15,

    // Stage 2 Production
    MSG_TELEM_25HZ     = 0x20,
    MSG_CMD_REQ        = 0x21,
    MSG_CMD_ACK        = 0x22,
    MSG_BLACKBOX_REQ   = 0x23,
    MSG_BLACKBOX_DATA  = 0x24,
    MSG_SET_LINK_MODE  = 0x25,
    MSG_SET_LINK_ACK   = 0x26,
    MSG_STM32_LINE     = 0x27, // Non-telemetry STM32 reply/event line (OK:R, EV:..., ST:...)

    // Stage 2 Pure ESP-NOW Firmware Transfer
    MSG_FW_BEGIN       = 0x30,
    MSG_FW_CHUNK       = 0x31,
    MSG_FW_ACK         = 0x32,
    MSG_FW_COMMIT      = 0x33,
    MSG_FW_PROGRESS    = 0x34,

    // Emergency Wi-Fi / AP Recovery OTA
    MSG_RECOVERY_WIFI  = 0x40,
    MSG_RECOVERY_ACK   = 0x41,
};

enum EspNowCmdCode : uint8_t {
    CMD_STM32_RAW      = 1, // Payload ASCII forwarded to STM32 Serial1
    CMD_REBOOT         = 2,
    CMD_PING_DIAG      = 3,
    CMD_SYNC_PROFILE   = 4, // Trigger profile sync (raw payload optional)
};

enum EspNowFwTarget : uint8_t {
    FW_TARGET_STM32_ISP = 0,
    FW_TARGET_ESP32_OTA = 1,
};

struct __attribute__((packed)) EspNowFrameHeader {
    uint8_t  magic0;
    uint8_t  magic1;
    uint8_t  ver;
    uint8_t  type;
    uint16_t seq;
    uint16_t len;
};

struct __attribute__((packed)) PairPayload {
    uint8_t role;       // 1 = coffee_node, 2 = nas_relay
    uint8_t channel;
    uint8_t lr_mode;
    uint8_t tx_qdbm;
    uint8_t mac[6];
};

struct __attribute__((packed)) HeartbeatPayload {
    uint8_t  role;         // 1 = coffee_node, 2 = nas_relay
    uint8_t  link_mode;    // EspNowLinkMode
    uint8_t  channel;
    uint8_t  tx_qdbm;
    int8_t   rx_rssi;      // Last RSSI measured from peer
    uint8_t  stm32_online; // 1 if STM32 D,... received within 2s
    uint8_t  is_brewing;   // 1 if b==1
    uint8_t  paired;
    uint32_t uptime_s;
    uint32_t free_heap;
    char     fw_ver[16];
};

struct __attribute__((packed)) Telem25HzHeader {
    uint32_t shot_id;
    uint16_t frame_seq;
    int16_t  scale_g_x10;    // Reserved for future NimBLE coffee scale (0.1g)
    int16_t  scale_flow_x10; // Reserved for future NimBLE coffee scale (0.1g/s)
    // Followed by raw ASCII D,...*XX payload (without CR/LF)
};

struct __attribute__((packed)) CmdReqHeader {
    uint16_t cmd_id;
    uint8_t  code;   // EspNowCmdCode
    uint8_t  flags;
    // Followed by optional ASCII command string
};

struct __attribute__((packed)) CmdAckHeader {
    uint16_t cmd_id;
    uint8_t  status; // 0 = OK, 1 = ERR
    uint8_t  reserved;
    // Followed by optional short ASCII message
};

struct __attribute__((packed)) SetLinkModePayload {
    uint8_t  target_mode;    // EspNowLinkMode (0 = ESP-NOW Relay, 1 = Direct Wi-Fi)
    uint8_t  wifi_timeout_s; // Auto-failback timeout in seconds (default 90)
    uint16_t reserved;
};

struct __attribute__((packed)) BlackboxReqPayload {
    uint32_t shot_id;
    uint16_t start_seq;
    uint16_t count; // Max frames requested
};

struct __attribute__((packed)) BlackboxDataHeader {
    uint32_t shot_id;
    uint16_t frame_seq;
    uint8_t  done;     // 1 = last frame / not found
    uint8_t  reserved;
    // Followed by raw ASCII D,... line (without CR/LF)
};

struct __attribute__((packed)) FwBeginPayload {
    uint8_t  target;        // EspNowFwTarget (0 = STM32_ISP, 1 = ESP32_OTA)
    uint8_t  reserved;
    uint16_t chunk_size;    // e.g. 200 bytes
    uint32_t total_size;
    uint32_t crc32;         // Standard IEEE CRC32 of full .bin
};

struct __attribute__((packed)) FwChunkHeader {
    uint32_t offset;
    uint16_t len;
    // Followed by `len` raw firmware bytes (<= 200B)
};

struct __attribute__((packed)) FwAckPayload {
    uint8_t  status;        // 0 = OK, 1 = NACK/RETRY, 2 = ERR_ABORT, 3 = COMPLETE
    uint8_t  target;
    uint16_t reserved;
    uint32_t next_offset;
};

struct __attribute__((packed)) FwProgressPayload {
    uint8_t  target;
    uint8_t  pct;           // 0..100, or 255 on error
    uint8_t  done;          // 1 = finished
    uint8_t  ok;            // 1 = success
    char     msg[48];
};

struct __attribute__((packed)) PingPayload {
    uint32_t tx_us;
    uint8_t  channel;
    uint8_t  tx_qdbm;
    uint8_t  lr_mode;
    uint8_t  reserved;
};

struct __attribute__((packed)) PongPayload {
    uint32_t echo_tx_us;
    int8_t   node_rx_rssi;
    uint8_t  channel;
    uint8_t  tx_qdbm;
    uint8_t  lr_mode;
    uint32_t node_uptime_ms;
};

struct __attribute__((packed)) StreamStartPayload {
    uint16_t count;
    uint16_t interval_ms;
    uint8_t  payload_len; // Target payload length of MSG_STREAM_DATA (e.g. 90)
    uint8_t  reserved;
};

struct __attribute__((packed)) StreamDataHeader {
    uint16_t idx;
    uint16_t total;
    int8_t   node_rx_rssi;
    uint8_t  flags;
};

struct __attribute__((packed)) SetRfPayload {
    uint8_t channel;
    uint8_t tx_qdbm;
    uint8_t lr_mode;
    uint8_t reserved;
};

// CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF)
inline uint16_t espnow_crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

// Incremental IEEE 802.3 CRC32 (matches Python zlib.crc32)
inline uint32_t espnow_crc32_update(uint32_t crc, const uint8_t* data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

inline size_t espnow_build_frame(uint8_t* out, size_t outCap, uint8_t type, uint16_t seq,
                                 const void* payload, uint16_t len) {
    if (len > ESPNOW_MAX_PAYLOAD) return 0;
    const size_t total = sizeof(EspNowFrameHeader) + len + sizeof(uint16_t);
    if (total > outCap) return 0;

    EspNowFrameHeader hdr;
    hdr.magic0 = ESPNOW_MAGIC_0;
    hdr.magic1 = ESPNOW_MAGIC_1;
    hdr.ver    = ESPNOW_PROTO_VER;
    hdr.type   = type;
    hdr.seq    = seq;
    hdr.len    = len;

    memcpy(out, &hdr, sizeof(hdr));
    if (len > 0 && payload != nullptr) {
        memcpy(out + sizeof(hdr), payload, len);
    }
    const uint16_t crc = espnow_crc16(out, sizeof(hdr) + len);
    memcpy(out + sizeof(hdr) + len, &crc, sizeof(crc));
    return total;
}

inline bool espnow_parse_frame(const uint8_t* raw, size_t rawLen,
                               EspNowFrameHeader& hdr, const uint8_t*& payload) {
    if (raw == nullptr || rawLen < sizeof(EspNowFrameHeader) + sizeof(uint16_t)) {
        return false;
    }
    memcpy(&hdr, raw, sizeof(hdr));
    if (hdr.magic0 != ESPNOW_MAGIC_0 || hdr.magic1 != ESPNOW_MAGIC_1 || hdr.ver != ESPNOW_PROTO_VER) {
        return false;
    }
    if (hdr.len > ESPNOW_MAX_PAYLOAD) return false;
    const size_t expected = sizeof(EspNowFrameHeader) + hdr.len + sizeof(uint16_t);
    if (rawLen != expected) return false;

    uint16_t rxCrc = 0;
    memcpy(&rxCrc, raw + sizeof(EspNowFrameHeader) + hdr.len, sizeof(rxCrc));
    const uint16_t calcCrc = espnow_crc16(raw, sizeof(EspNowFrameHeader) + hdr.len);
    if (rxCrc != calcCrc) return false;

    payload = raw + sizeof(EspNowFrameHeader);
    return true;
}

inline void espnow_mac_to_str(const uint8_t mac[6], char out[18]) {
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

inline bool espnow_mac_valid(const uint8_t mac[6]) {
    bool allZero = true;
    bool allFF   = true;
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0x00) allZero = false;
        if (mac[i] != 0xFF) allFF   = false;
    }
    return !allZero && !allFF;
}

// ============================================================================
// Per-packet RSSI Sniffer for ESP-IDF 4.4 / Arduino-ESP32 2.0.17
// ============================================================================

struct EspNowRssiTracker {
    volatile int8_t  lastRssi = -127;
    volatile uint8_t lastMac[6] = {0};
    volatile uint32_t rxMgmtCount = 0;
};

inline EspNowRssiTracker& espnow_rssi_tracker() {
    static EspNowRssiTracker tracker;
    return tracker;
}

inline void espnow_promiscuous_rx_cb(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT || buf == nullptr) return;
    const wifi_promiscuous_pkt_t* pkt = reinterpret_cast<const wifi_promiscuous_pkt_t*>(buf);
    const uint8_t* p = pkt->payload;
    const unsigned len = pkt->rx_ctrl.sig_len;
    // IEEE 802.11 Vendor-Specific Action Frame (ESP-NOW):
    // Frame Control[0] == 0xD0, Category[24] == 0x7F, Espressif OUI[25..27] == 18:FE:34
    if (len >= 28 && p[0] == 0xD0 && p[24] == 0x7F &&
        p[25] == 0x18 && p[26] == 0xFE && p[27] == 0x34) {
        EspNowRssiTracker& t = espnow_rssi_tracker();
        t.lastRssi = static_cast<int8_t>(pkt->rx_ctrl.rssi);
        for (int i = 0; i < 6; ++i) {
            t.lastMac[i] = p[10 + i]; // Addr2 = Sender MAC
        }
        t.rxMgmtCount = t.rxMgmtCount + 1;
    }
}

inline void espnow_install_rssi_sniffer() {
    wifi_promiscuous_filter_t filt;
    filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(&espnow_promiscuous_rx_cb);
    esp_wifi_set_promiscuous(true);
}

inline bool espnow_apply_rf(uint8_t channel, uint8_t tx_qdbm, bool lr_mode) {
    if (channel < 1 || channel > 13) channel = ESPNOW_DEFAULT_CHANNEL;
    if (tx_qdbm < 8)  tx_qdbm = 8;
    if (tx_qdbm > 78) tx_qdbm = 78;

    esp_wifi_set_ps(WIFI_PS_NONE);
    const uint8_t proto = lr_mode
        ? WIFI_PROTOCOL_LR
        : (WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    esp_err_t e1 = esp_wifi_set_protocol(WIFI_IF_STA, proto);
    esp_err_t e2 = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    esp_err_t e3 = esp_wifi_set_max_tx_power(static_cast<int8_t>(tx_qdbm));
    return (e1 == ESP_OK && e2 == ESP_OK && e3 == ESP_OK);
}

inline bool espnow_ensure_peer(const uint8_t mac[6]) {
    if (esp_now_is_peer_exist(mac)) return true;
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0; // Follow current Wi-Fi channel dynamically
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    return (esp_now_add_peer(&peer) == ESP_OK);
}
