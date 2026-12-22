#include <Arduino.h>
#include <ArduinoJson.h>
#include <ArduinoOTA.h>
#include <ElegantOTA.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <esp_ota_ops.h>
#include <esp_wifi.h>

#include "config.h"
#include "stm32_isp.h"
#include "web_ui.h"

namespace {

Preferences prefs;
WebServer server(80);
WebSocketsServer wsServer(81);

String cfgSsid;
String cfgPass;
String cfgNasUp;
String cfgNasVer;
String cfgTxPwr = "8.5";
wifi_power_t g_txPowerEnum = WIFI_POWER_8_5dBm;

TelemetryFrame g_tf;
bool g_simEnabled = false;
bool g_uartPaused = false;
bool g_apActive = false;
bool g_otaRollbackConfirmed = false;
bool g_profilesSynced = false;
uint32_t g_wifiConnectedAtMs = 0;

// Simulator state
uint32_t g_lastSimMs = 0;
uint32_t g_simStartMs = 0;

// UART1 line buffer
String g_uart1Line;

// USB-CDC CLI line buffer
String g_cliLine;

// Shot recording state
int g_prevBrewing = 0;
File g_shotFile;
bool g_shotRecording = false;
uint32_t g_shotMaxBrewMs = 0;
float    g_shotMaxPress = 0.0f;
uint32_t g_shotHpFrames = 0;
uint32_t g_lastRetryUploadMs = 0;
uint32_t g_wifiDownSinceMs = 0;
uint32_t g_lastWifiReconnectMs = 0;
uint32_t g_lastNasOtaCheckMs = 0;

// Extraction filter thresholds (discard flush/warm-up CSVs)
constexpr uint32_t SHOT_MIN_DURATION_MS  = 10000;  // >= 10s
constexpr float    SHOT_MIN_PEAK_PRESS   = 3.0f;   // >= 3.0 Bar peak
constexpr float    SHOT_HP_THRESHOLD_BAR = 3.0f;   // sustained pressure threshold
constexpr uint32_t SHOT_MIN_HP_FRAMES    = 25;     // >= 25 frames at >= 3.0 Bar (~1.0s @ 25Hz)

void sendCorsHeaders() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
    server.sendHeader("Connection", "close");
}

void broadcastInfo(const String& msg) {
    JsonDocument doc;
    doc["type"] = "info";
    doc["msg"] = msg;
    String out;
    serializeJson(doc, out);
    wsServer.broadcastTXT(out);
}

void broadcastTelemetry(const TelemetryFrame& tf) {
    JsonDocument doc;
    doc["t"]    = tf.brewMs;
    doc["p"]    = serialized(String(tf.press, 2));
    doc["f"]    = serialized(String(tf.targetFlow, 2));
    doc["rpm"]  = serialized(String(tf.rpm, 0));
    doc["trpm"] = serialized(String(tf.targetRpm, 0));
    doc["v"]    = serialized(String(tf.volt, 2));
    doc["va"]   = serialized(String(tf.voltAct, 2));
    doc["b"]    = tf.isBrewing;
    doc["s"]    = tf.step;
    doc["e"]    = tf.trip;
    doc["m"]    = tf.arbMode;
    doc["sim"]  = g_simEnabled ? 1 : 0;

    String out;
    serializeJson(doc, out);
    wsServer.broadcastTXT(out);
}

bool uploadFileToNas(const String& path, const char* contentType, const char* espressoType) {
    if (WiFi.status() != WL_CONNECTED || cfgNasUp.length() == 0) {
        return false;
    }
    File f = LittleFS.open(path, FILE_READ);
    if (!f) return false;
    size_t fsize = f.size();

    String fname = path;
    if (fname.startsWith("/")) fname = fname.substring(1);

    HTTPClient http;
    http.setTimeout(8000);
    if (!http.begin(cfgNasUp)) {
        f.close();
        return false;
    }
    http.addHeader("Content-Type", contentType);
    http.addHeader("X-Espresso-Type", espressoType);
    http.addHeader("X-Espresso-Name", fname);
    http.addHeader("X-Espresso-Size", String(fsize));
    int code = http.sendRequest("POST", &f, fsize);
    http.end();
    f.close();

    if ((code >= 200 && code < 300) || code == 409) {
        LittleFS.remove(path);
        Serial.printf("[NAS] %s & removed %s (%s, HTTP %d)\n",
                      code == 409 ? "Duplicate skipped" : "Uploaded",
                      path.c_str(), espressoType, code);
        return true;
    }
    Serial.printf("[NAS] Upload failed %s (%s, HTTP %d)\n", path.c_str(), espressoType, code);
    return false;
}

void retryPendingShots() {
    if (g_tf.isBrewing != 0 || g_shotRecording) return;
    if (WiFi.status() != WL_CONNECTED || cfgNasUp.length() == 0) return;
    File root = LittleFS.open("/");
    if (!root || !root.isDirectory()) return;

    File file = root.openNextFile();
    while (file) {
        String name = String(file.name());
        if (!name.startsWith("/")) name = "/" + name;
        file.close();
        if (name != "/shot_active.csv" && name.startsWith("/shot_") && name.endsWith(".csv")) {
            uploadFileToNas(name, "text/csv", "shot");
            break;  // Upload one per cycle to avoid blocking 20Hz loop
        }
        if (name.startsWith("/fault_") && name.endsWith(".json")) {
            uploadFileToNas(name, "application/json", "fault");
            break;
        }
        file = root.openNextFile();
    }
}

void handleShotRecording(const TelemetryFrame& tf) {
    if (g_prevBrewing == 0 && tf.isBrewing == 1) {
        g_shotFile = LittleFS.open("/shot_active.csv", FILE_WRITE);
        g_shotMaxBrewMs = 0;
        g_shotMaxPress = 0.0f;
        g_shotHpFrames = 0;
        if (g_shotFile) {
            g_shotFile.println("t,p,f,rpm,trpm,v,va,b,s,e,m");
            g_shotRecording = true;
            Serial.println("[SHOT] Recording started");
        }
    }

    if (g_shotRecording && tf.isBrewing == 1 && g_shotFile) {
        if (tf.brewMs > g_shotMaxBrewMs) g_shotMaxBrewMs = tf.brewMs;
        if (tf.press > g_shotMaxPress) g_shotMaxPress = tf.press;
        if (tf.press >= SHOT_HP_THRESHOLD_BAR) g_shotHpFrames++;

        g_shotFile.printf("%lu,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%d,%d,%d,%d\n",
                          static_cast<unsigned long>(tf.brewMs),
                          tf.press, tf.targetFlow, tf.rpm, tf.targetRpm,
                          tf.volt, tf.voltAct, tf.isBrewing, tf.step, tf.trip, tf.arbMode);
    }

    if (g_prevBrewing == 1 && tf.isBrewing == 0 && g_shotRecording) {
        if (g_shotFile) g_shotFile.close();
        g_shotRecording = false;

        bool isExtraction = (g_shotMaxBrewMs >= SHOT_MIN_DURATION_MS &&
                             g_shotMaxPress >= SHOT_MIN_PEAK_PRESS &&
                             g_shotHpFrames >= SHOT_MIN_HP_FRAMES);
        String summary = "dur=" + String(g_shotMaxBrewMs / 1000.0f, 1) +
                         "s, maxP=" + String(g_shotMaxPress, 2) +
                         "B, hpFrames=" + String(g_shotHpFrames);
        if (isExtraction) {
            String archived = "/shot_" + String(millis()) + ".csv";
            LittleFS.rename("/shot_active.csv", archived);
            String msg = "[SHOT] Accepted (" + summary + "): " + archived;
            Serial.println(msg);
            broadcastInfo(msg);
            uploadFileToNas(archived, "text/csv", "shot");
        } else {
            LittleFS.remove("/shot_active.csv");
            String msg = "[SHOT] Discarded non-extraction (" + summary + ")";
            Serial.println(msg);
            broadcastInfo(msg);
        }
    }

    g_prevBrewing = tf.isBrewing;
}

bool verifyAndStripXor(const String& rawLine, String& bodyOut) {
    bodyOut = rawLine;
    int starIdx = rawLine.indexOf('*');
    if (starIdx > 0 && starIdx + 3 <= static_cast<int>(rawLine.length())) {
        uint8_t calcXor = 0;
        for (int i = 0; i < starIdx; ++i) {
            calcXor ^= static_cast<uint8_t>(rawLine[i]);
        }
        uint8_t rxXor = static_cast<uint8_t>(strtoul(rawLine.substring(starIdx + 1, starIdx + 3).c_str(), nullptr, 16));
        if (calcXor != rxXor) {
            return false;
        }
        bodyOut = rawLine.substring(0, starIdx);
    }
    return true;
}

int splitFields(const String& body, String* out, int maxFields) {
    int count = 0;
    int pos = 0;
    while (count < maxFields) {
        int comma = body.indexOf(',', pos);
        if (comma < 0) {
            out[count++] = body.substring(pos);
            break;
        }
        out[count++] = body.substring(pos, comma);
        pos = comma + 1;
    }
    return count;
}

bool parseTelemetryLine(const String& rawLine, TelemetryFrame& out) {
    if (!rawLine.startsWith("D,")) return false;
    String body;
    if (!verifyAndStripXor(rawLine, body)) return false;

    // D,<brew_ms>,<press>,<target_flow>,<rpm>,<target_rpm>,<volt>,<is_brewing>,<step>,<trip>[,<volt_act>]
    String f[12];
    int count = splitFields(body, f, 12);
    if (count < 10) return false;

    out.brewMs     = strtoul(f[1].c_str(), nullptr, 10);
    out.press      = f[2].toFloat();
    out.targetFlow = f[3].toFloat();
    out.rpm        = f[4].toFloat();
    out.targetRpm  = f[5].toFloat();
    out.volt       = f[6].toFloat();
    out.isBrewing  = f[7].toInt();
    out.step       = f[8].toInt();
    out.trip       = f[9].toInt();
    if (count >= 11) {
        out.voltAct = f[10].toFloat();
    } else {
        out.voltAct = (out.volt > 2.15f) ? 2.15f : (out.volt < 0.0f ? 0.0f : out.volt);
    }
    if (count >= 12) {
        out.arbMode = f[11].toInt();
    } else {
        out.arbMode = (out.press >= 8.70f) ? 1 : 0;
    }
    out.lastRxMs   = millis();
    return true;
}

bool handleEventLine(const String& rawLine) {
    if (rawLine.startsWith("SOE,")) {
        String body;
        if (!verifyAndStripXor(rawLine, body)) return true;
        String f[6];
        int count = splitFields(body, f, 6);
        if (count >= 5) {
            JsonDocument doc;
            doc["type"] = "soe";
            doc["seq"]  = strtoul(f[1].c_str(), nullptr, 10);
            doc["ms"]   = strtoul(f[2].c_str(), nullptr, 10);
            doc["code"] = f[3].toInt();
            doc["arg"]  = strtoul(f[4].c_str(), nullptr, 10);
            String out;
            serializeJson(doc, out);
            wsServer.broadcastTXT(out);
            Serial.printf("[SOE] %s\n", body.c_str());
        }
        return true;
    }

    if (rawLine.startsWith("E,")) {
        String body;
        if (!verifyAndStripXor(rawLine, body)) return true;
        // E,<sys_ms>,<code>,<name>,<step>,<p>,<rpm>,<trpm>,<vcmd>,<vact>,<dac_cr>,<cap>,<cnt>,<hb>
        String f[15];
        int count = splitFields(body, f, 15);
        if (count >= 14) {
            JsonDocument doc;
            doc["type"] = "fault";
            JsonObject d = doc["data"].to<JsonObject>();
            d["ms"]     = strtoul(f[1].c_str(), nullptr, 10);
            d["code"]   = f[2].toInt();
            d["name"]   = f[3];
            d["step"]   = f[4].toInt();
            d["p"]      = f[5].toFloat();
            d["rpm"]    = f[6].toFloat();
            d["trpm"]   = f[7].toFloat();
            d["vcmd"]   = f[8].toFloat();
            d["vact"]   = f[9].toFloat();
            d["dac_cr"] = f[10];
            d["cap"]    = strtoul(f[11].c_str(), nullptr, 10);
            d["cnt"]    = strtoul(f[12].c_str(), nullptr, 10);
            d["hb"]     = f[13].toFloat();

            String wsOut;
            serializeJson(doc, wsOut);
            wsServer.broadcastTXT(wsOut);

            String archived = "/fault_" + String(millis()) + ".json";
            File wf = LittleFS.open(archived, FILE_WRITE);
            if (wf) {
                serializeJson(d, wf);
                wf.close();
                Serial.printf("[FAULT] Saved snapshot %s\n", archived.c_str());
                uploadFileToNas(archived, "application/json", "fault");
            }
        }
        return true;
    }

    return false;
}

void ensureDefaultProfiles() {
    if (LittleFS.exists(PROFILES_PATH)) return;
    File f = LittleFS.open(PROFILES_PATH, FILE_WRITE);
    if (!f) return;
    f.print(
        "[{\"name\":\"01: SLAYER (LIGHT)\",\"steps\":["
        "{\"name\":\"FILL\",\"startFlow\":4.0,\"endFlow\":3.0,\"durationMs\":4000,\"exitType\":1,\"exitThreshold\":3.0},"
        "{\"name\":\"BLOOM\",\"startFlow\":1.0,\"endFlow\":1.0,\"durationMs\":8000,\"exitType\":0,\"exitThreshold\":0.0},"
        "{\"name\":\"RAMP\",\"startFlow\":1.0,\"endFlow\":2.5,\"durationMs\":3000,\"exitType\":0,\"exitThreshold\":0.0},"
        "{\"name\":\"BREW\",\"startFlow\":2.5,\"endFlow\":2.0,\"durationMs\":25000,\"exitType\":0,\"exitThreshold\":0.0}"
        "]},{\"name\":\"02: TRADITIONAL\",\"steps\":["
        "{\"name\":\"PREWET\",\"startFlow\":2.0,\"endFlow\":2.0,\"durationMs\":5000,\"exitType\":1,\"exitThreshold\":4.0},"
        "{\"name\":\"BREW\",\"startFlow\":2.5,\"endFlow\":2.5,\"durationMs\":18000,\"exitType\":0,\"exitThreshold\":0.0},"
        "{\"name\":\"DECLINE\",\"startFlow\":2.5,\"endFlow\":1.0,\"durationMs\":6000,\"exitType\":0,\"exitThreshold\":0.0}"
        "]},{\"name\":\"03: TURBO SHOT\",\"steps\":["
        "{\"name\":\"FILL\",\"startFlow\":3.5,\"endFlow\":3.5,\"durationMs\":4000,\"exitType\":1,\"exitThreshold\":6.0},"
        "{\"name\":\"FAST_EXT\",\"startFlow\":3.5,\"endFlow\":3.5,\"durationMs\":15000,\"exitType\":0,\"exitThreshold\":0.0}"
        "]},{\"name\":\"04: SLAYER (TRUE)\",\"steps\":["
        "{\"name\":\"FILL\",\"startFlow\":3.0,\"endFlow\":2.0,\"durationMs\":4000,\"exitType\":1,\"exitThreshold\":2.0},"
        "{\"name\":\"SLAYER_PI\",\"startFlow\":1.1,\"endFlow\":2.0,\"durationMs\":16000,\"exitType\":1,\"exitThreshold\":5.5},"
        "{\"name\":\"BREW\",\"startFlow\":2.8,\"endFlow\":2.5,\"durationMs\":12000,\"exitType\":0,\"exitThreshold\":0.0},"
        "{\"name\":\"FINISH\",\"startFlow\":2.5,\"endFlow\":1.5,\"durationMs\":3000,\"exitType\":0,\"exitThreshold\":0.0}"
        "]}]");
    f.close();
    Serial.println("[PROF] Created default /profiles.json in LittleFS");
}

String sanitizeCsvToken(const String& in, size_t maxLen) {
    String out;
    for (size_t i = 0; i < in.length() && out.length() < maxLen; ++i) {
        char c = in[i];
        if (c == ',' || c == '\r' || c == '\n' || c == '*') c = ' ';
        out += c;
    }
    out.trim();
    return out;
}

bool sendStm32CmdWaitAck(const char* cmd, const char* expectedAck, uint32_t timeoutMs = 120) {
    for (int attempt = 0; attempt < 2; ++attempt) {
        Serial1.print(cmd);
        Serial1.print("\r\n");
        uint32_t start = millis();
        String rxLine;
        while (millis() - start < timeoutMs) {
            while (Serial1.available()) {
                char c = static_cast<char>(Serial1.read());
                if (c == '\n') {
                    rxLine.trim();
                    if (rxLine == expectedAck) {
                        return true;
                    }
                    if (rxLine.startsWith("ERR:")) {
                        Serial.printf("[PROF] STM32 rejected '%s': %s\n", cmd, rxLine.c_str());
                        return false;
                    }
                    handleEventLine(rxLine);
                    rxLine = "";
                } else if (c != '\r' && rxLine.length() < 220) {
                    rxLine += c;
                }
            }
            yield();
        }
    }
    Serial.printf("[PROF] ACK timeout for '%s' (expected %s)\n", cmd, expectedAck);
    return false;
}

bool syncProfilesToStm32(String& msgOut) {
    if (g_uartPaused || g_tf.isBrewing != 0) {
        msgOut = "Deferred: UART paused or brewing";
        return false;
    }
    File f = LittleFS.open(PROFILES_PATH, FILE_READ);
    if (!f) {
        msgOut = "Missing /profiles.json";
        return false;
    }
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, f);
    f.close();
    if (err || !doc.is<JsonArray>()) {
        msgOut = "Invalid /profiles.json";
        return false;
    }

    JsonArray arr = doc.as<JsonArray>();
    int profCount = 0;
    int stepTotal = 0;
    int ackFail = 0;
    char cmdBuf[96];
    char ackBuf[24];
    for (int p = 0; p < MAX_PROFILES; ++p) {
        if (p < static_cast<int>(arr.size())) {
            JsonObject pobj = arr[p];
            String pname = sanitizeCsvToken(pobj["name"] | String("PROFILE " + String(p + 1)), 22);
            JsonArray steps = pobj["steps"];
            int scnt = steps.isNull() ? 0 : static_cast<int>(steps.size());
            if (scnt > MAX_RECIPE_STEPS) scnt = MAX_RECIPE_STEPS;

            for (int s = 0; s < scnt; ++s) {
                JsonObject sobj = steps[s];
                String sname = sanitizeCsvToken(sobj["name"] | String("S" + String(s + 1)), 9);
                float sf = sobj["startFlow"] | 2.0f;
                float ef = sobj["endFlow"] | 2.0f;
                uint32_t dur = sobj["durationMs"] | 5000u;
                int et = sobj["exitType"] | 0;
                float ethr = sobj["exitThreshold"] | 0.0f;
                snprintf(cmdBuf, sizeof(cmdBuf), "R,%d,%d,%.1f,%.1f,%lu,%d,%.1f,%s",
                         p, s, sf, ef, static_cast<unsigned long>(dur), et, ethr, sname.c_str());
                snprintf(ackBuf, sizeof(ackBuf), "OK:R,%d,%d", p, s);
                if (!sendStm32CmdWaitAck(cmdBuf, ackBuf)) ackFail++;
                stepTotal++;
            }
            snprintf(cmdBuf, sizeof(cmdBuf), "L,%d,%d,%s", p, scnt, pname.c_str());
            snprintf(ackBuf, sizeof(ackBuf), "OK:L,%d,%d", p, scnt);
            if (!sendStm32CmdWaitAck(cmdBuf, ackBuf)) ackFail++;
            if (scnt > 0) profCount++;
        } else {
            snprintf(cmdBuf, sizeof(cmdBuf), "L,%d,0,", p);
            snprintf(ackBuf, sizeof(ackBuf), "OK:L,%d,0", p);
            if (!sendStm32CmdWaitAck(cmdBuf, ackBuf, 80)) ackFail++;
        }
    }
    g_profilesSynced = (ackFail == 0);
    msgOut = "Synced " + String(profCount) + " profiles (" + String(stepTotal) + " steps) to STM32" +
             (ackFail > 0 ? (", ackFail=" + String(ackFail)) : "");
    Serial.printf("[PROF] %s\n", msgOut.c_str());
    broadcastInfo(msgOut);
    return (ackFail == 0);
}

bool isAllowedCmd(const String& cmd) {
    if (cmd == "S" || cmd == "B1" || cmd == "B0" || cmd == "W1" || cmd == "W0" || cmd == "C" || cmd == "Q") {
        return true;
    }
    if (cmd.length() == 2 && cmd[0] == 'N' && cmd[1] >= '0' && cmd[1] <= '9') {
        return true;
    }
    return false;
}

void stepSimulator() {
    uint32_t now = millis();
    if (now - g_lastSimMs < SIM_INTERVAL_MS) return;
    g_lastSimMs = now;

    uint32_t elapsed = now - g_simStartMs;
    // 28s cycle: 0..24s brewing, 24..28s idle
    uint32_t cycle = elapsed % 28000;

    TelemetryFrame sim;
    sim.lastRxMs = now;
    sim.trip = 0;

    if (cycle < 24000) {
        sim.isBrewing = 1;
        sim.brewMs = cycle;
        if (cycle < 4000) {
            // Pre-infusion
            sim.step = 1;
            sim.targetFlow = 3.5f;
            sim.press = 0.5f + 2.0f * (cycle / 4000.0f);
            sim.targetRpm = 900.0f;
            sim.rpm = 880.0f + random(-15, 16);
        } else if (cycle < 9000) {
            // Pressure ramp to 8.8 Bar
            sim.step = 2;
            sim.targetFlow = 2.5f;
            float k = (cycle - 4000) / 5000.0f;
            sim.press = 2.5f + 6.3f * k;
            sim.targetRpm = 1400.0f + 400.0f * k;
            sim.rpm = sim.targetRpm + random(-20, 21);
        } else if (cycle < 18000) {
            // Flat 8.8 Bar extraction
            sim.step = 3;
            sim.targetFlow = 2.0f;
            sim.press = 8.8f + (random(-10, 11) * 0.01f);
            sim.targetRpm = 1650.0f;
            sim.rpm = 1650.0f + random(-15, 16);
        } else {
            // Decline
            sim.step = 4;
            sim.targetFlow = 1.6f;
            float k = (cycle - 18000) / 6000.0f;
            sim.press = 8.8f - 3.0f * k;
            sim.targetRpm = 1650.0f - 450.0f * k;
            sim.rpm = sim.targetRpm + random(-15, 16);
        }
        sim.volt = 0.55f + (sim.rpm / 2500.0f) * 2.2f;
        sim.voltAct = (sim.volt > 2.15f) ? 2.15f : sim.volt;
    } else {
        sim.isBrewing = 0;
        sim.brewMs = 0;
        sim.step = 0;
        sim.press = 0.0f;
        sim.targetFlow = 0.0f;
        sim.rpm = 0.0f;
        sim.targetRpm = 0.0f;
        sim.volt = 0.0f;
        sim.voltAct = 0.0f;
    }

    g_tf = sim;
    broadcastTelemetry(g_tf);
}

void checkNasOta() {
    if (WiFi.status() != WL_CONNECTED || cfgNasVer.length() == 0) return;
    if (g_tf.isBrewing != 0) return;

    HTTPClient http;
    http.setTimeout(1500);
    if (!http.begin(cfgNasVer)) return;
    int code = http.GET();
    if (code != HTTP_CODE_OK) {
        http.end();
        return;
    }
    String body = http.getString();
    http.end();

    JsonDocument doc;
    if (deserializeJson(doc, body) != DeserializationError::Ok) return;
    String remoteVer = doc["version"] | "";
    String fwUrl = doc["esp32_url"] | "";
    if (remoteVer.length() == 0 || fwUrl.length() == 0 || remoteVer == FW_VERSION) return;

    Serial.printf("[OTA] New NAS version %s (current %s), updating from %s\n",
                  remoteVer.c_str(), FW_VERSION, fwUrl.c_str());
    broadcastInfo("Starting NAS OTA -> " + remoteVer);

    WiFiClient client;
    httpUpdate.rebootOnUpdate(true);
    t_httpUpdate_return ret = httpUpdate.update(client, fwUrl);
    if (ret == HTTP_UPDATE_FAILED) {
        Serial.printf("[OTA] Failed (%d): %s\n",
                      httpUpdate.getLastError(), httpUpdate.getLastErrorString().c_str());
    }
}

wifi_power_t parseTxPower(const String& s, String& normalized) {
    String v = s;
    v.trim();
    if (v == "11" || v == "11.0") { normalized = "11"; return WIFI_POWER_11dBm; }
    if (v == "13" || v == "13.0") { normalized = "13"; return WIFI_POWER_13dBm; }
    if (v == "15" || v == "15.0") { normalized = "15"; return WIFI_POWER_15dBm; }
    if (v == "17" || v == "17.0") { normalized = "17"; return WIFI_POWER_17dBm; }
    if (v == "19.5") { normalized = "19.5"; return WIFI_POWER_19_5dBm; }
    normalized = "8.5";
    return WIFI_POWER_8_5dBm;
}

void applyWifiRfSettings() {
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.setTxPower(g_txPowerEnum);
}

void setupWiFi() {
    prefs.begin("espresso", true);
    cfgSsid   = prefs.getString("ssid", "");
    cfgPass   = prefs.getString("pass", "");
    cfgNasUp  = prefs.getString("nas_up", "");
    cfgNasVer = prefs.getString("nas_ver", "");
    cfgTxPwr  = prefs.getString("txpwr", "8.5");
    prefs.end();

    g_txPowerEnum = parseTxPower(cfgTxPwr, cfgTxPwr);

    if (cfgSsid.length() > 0) {
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.begin(cfgSsid.c_str(), cfgPass.c_str());
        applyWifiRfSettings();
        Serial.printf("[WIFI] Connecting to %s (%s dBm, sleep=OFF)...\n",
                      cfgSsid.c_str(), cfgTxPwr.c_str());

        uint32_t start = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
            delay(200);
        }
    }

    if (WiFi.status() == WL_CONNECTED) {
        g_wifiConnectedAtMs = millis();
        applyWifiRfSettings();
        Serial.printf("[WIFI] Connected! IP: %s | RSSI: %d dBm | TX: %s dBm\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI(), cfgTxPwr.c_str());
    } else {
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP(AP_FALLBACK_SSID, AP_FALLBACK_PASS);
        applyWifiRfSettings();
        g_apActive = true;
        Serial.printf("[WIFI] Fallback AP started: %s / %s (IP: %s, %s dBm)\n",
                      AP_FALLBACK_SSID, AP_FALLBACK_PASS,
                      WiFi.softAPIP().toString().c_str(), cfgTxPwr.c_str());
    }
}

void setupWebAndOta() {
    server.on("/", HTTP_GET, []() {
        server.sendHeader("Connection", "close");
        server.send_P(200, "text/html", WEB_UI_HTML);
    });

    server.on("/favicon.ico", HTTP_GET, []() {
        server.sendHeader("Connection", "close");
        server.send(204);
    });

    server.on("/api/status", HTTP_GET, []() {
        JsonDocument doc;
        doc["fw"]       = FW_VERSION;
        doc["ip"]       = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
        doc["rssi"]     = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
        doc["txpwr"]    = cfgTxPwr;
        doc["sim"]      = g_simEnabled ? 1 : 0;
        doc["nas_up"]   = cfgNasUp;
        doc["nas_ver"]  = cfgNasVer;
        doc["synced"]   = g_profilesSynced ? 1 : 0;
        doc["fs_used"]  = static_cast<uint32_t>(LittleFS.usedBytes());
        doc["fs_total"] = static_cast<uint32_t>(LittleFS.totalBytes());
        String out;
        serializeJson(doc, out);
        sendCorsHeaders();
        server.send(200, "application/json", out);
    });

    server.on("/api/txpwr", HTTP_ANY, []() {
        if (server.hasArg("val")) {
            g_txPowerEnum = parseTxPower(server.arg("val"), cfgTxPwr);
            prefs.begin("espresso", false);
            prefs.putString("txpwr", cfgTxPwr);
            prefs.end();
            applyWifiRfSettings();
        }
        String msg = "TX power set to " + cfgTxPwr + " dBm";
        broadcastInfo(msg);
        sendCorsHeaders();
        server.send(200, "text/plain", msg);
    });

    server.on("/api/sim", HTTP_GET, []() {
        if (server.hasArg("on")) {
            g_simEnabled = (server.arg("on") == "1");
            if (g_simEnabled) g_simStartMs = millis();
        }
        String msg = String("Simulator ") + (g_simEnabled ? "ON" : "OFF");
        broadcastInfo(msg);
        sendCorsHeaders();
        server.send(200, "text/plain", msg);
    });

    server.on("/api/cmd", HTTP_POST, []() {
        String cmd = server.arg("c");
        cmd.trim();
        cmd.toUpperCase();
        sendCorsHeaders();
        if (g_uartPaused) {
            server.send(409, "application/json", "{\"ok\":0,\"msg\":\"UART paused\"}");
            return;
        }
        if (!isAllowedCmd(cmd)) {
            server.send(400, "application/json", "{\"ok\":0,\"msg\":\"Command not in whitelist\"}");
            return;
        }
        Serial1.print(cmd);
        Serial1.print("\r\n");
        Serial.printf("[CMD] Sent to STM32: %s\n", cmd.c_str());
        server.send(200, "application/json", "{\"ok\":1,\"cmd\":\"" + cmd + "\"}");
    });

    server.on("/api/profiles", HTTP_GET, []() {
        ensureDefaultProfiles();
        sendCorsHeaders();
        File f = LittleFS.open(PROFILES_PATH, FILE_READ);
        if (!f) {
            server.send(500, "application/json", "[]");
            return;
        }
        String body = f.readString();
        f.close();
        server.send(200, "application/json", body);
    });

    server.on("/api/profiles", HTTP_POST, []() {
        sendCorsHeaders();
        String body = server.arg("plain");
        if (body.length() == 0) body = server.arg("data");
        if (body.length() == 0) {
            server.send(400, "application/json", "{\"ok\":0,\"msg\":\"Empty body\"}");
            return;
        }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, body);
        if (err || !doc.is<JsonArray>()) {
            server.send(400, "application/json", "{\"ok\":0,\"msg\":\"Invalid JSON array\"}");
            return;
        }
        JsonArray arr = doc.as<JsonArray>();
        if (arr.size() == 0 || arr.size() > MAX_PROFILES) {
            server.send(400, "application/json", "{\"ok\":0,\"msg\":\"Profile count must be 1..10\"}");
            return;
        }
        for (size_t i = 0; i < arr.size(); ++i) {
            JsonArray steps = arr[i]["steps"];
            if (!steps.isNull() && steps.size() > MAX_RECIPE_STEPS) {
                server.send(400, "application/json", "{\"ok\":0,\"msg\":\"Each profile max 15 steps\"}");
                return;
            }
        }
        File wf = LittleFS.open(PROFILES_PATH, FILE_WRITE);
        if (!wf) {
            server.send(500, "application/json", "{\"ok\":0,\"msg\":\"Failed to write LittleFS\"}");
            return;
        }
        serializeJson(doc, wf);
        wf.close();
        g_profilesSynced = false;
        String syncMsg;
        bool synced = syncProfilesToStm32(syncMsg);
        server.send(200, "application/json",
                    "{\"ok\":1,\"synced\":" + String(synced ? 1 : 0) + ",\"msg\":\"" + syncMsg + "\"}");
    });

    server.on("/api/profiles/sync", HTTP_POST, []() {
        sendCorsHeaders();
        String syncMsg;
        bool ok = syncProfilesToStm32(syncMsg);
        server.send(ok ? 200 : 409, "application/json",
                    "{\"ok\":" + String(ok ? 1 : 0) + ",\"msg\":\"" + syncMsg + "\"}");
    });

    server.on("/api/config", HTTP_POST, []() {
        prefs.begin("espresso", false);
        if (server.hasArg("ssid") && server.arg("ssid").length() > 0) {
            prefs.putString("ssid", server.arg("ssid"));
            prefs.putString("pass", server.arg("pass"));
        }
        if (server.hasArg("nas_up") && server.arg("nas_up").length() > 0) prefs.putString("nas_up", server.arg("nas_up"));
        if (server.hasArg("nas_ver") && server.arg("nas_ver").length() > 0) prefs.putString("nas_ver", server.arg("nas_ver"));
        if (server.hasArg("txpwr")) {
            g_txPowerEnum = parseTxPower(server.arg("txpwr"), cfgTxPwr);
            prefs.putString("txpwr", cfgTxPwr);
        }
        prefs.end();
        sendCorsHeaders();
        server.send(200, "text/plain", "Saved to NVS. Rebooting...");
        delay(500);
        ESP.restart();
    });

    server.on("/api/shots", HTTP_GET, []() {
        String list;
        File root = LittleFS.open("/");
        File f = root.openNextFile();
        while (f) {
            list += String(f.name()) + " (" + String(f.size()) + " B)\n";
            f.close();
            f = root.openNextFile();
        }
        if (list.length() == 0) list = "(empty)";
        sendCorsHeaders();
        server.send(200, "text/plain", list);
    });

    server.on("/api/stm32_flash", HTTP_POST, []() {
        if (g_tf.isBrewing != 0) {
            sendCorsHeaders();
            server.send(409, "text/plain", "Rejected: brewing in progress");
            return;
        }
        String url = server.arg("url");
        if (url.length() == 0) {
            sendCorsHeaders();
            server.send(400, "text/plain", "Missing url");
            return;
        }
        g_uartPaused = true;
        broadcastInfo("Flashing STM32 from " + url);
        IspResult res = stm32IspFlashFromUrl(url, g_tf, [](int pct, const String& msg) {
            broadcastInfo("STM32 Flash " + String(pct) + "%: " + msg);
            wsServer.loop();
        });
        g_uartPaused = false;
        g_profilesSynced = false;
        broadcastInfo(res.message);
        sendCorsHeaders();
        server.send(res.ok ? 200 : 500, "text/plain", res.message);
    });

    server.onNotFound([]() {
        if (server.method() == HTTP_OPTIONS) {
            sendCorsHeaders();
            server.send(204);
            return;
        }
        sendCorsHeaders();
        server.send(404, "text/plain", "Not found");
    });

    ElegantOTA.begin(&server);
    ElegantOTA.onStart([]() {
        if (g_tf.isBrewing != 0) {
            Serial.println("[OTA] Warning: ElegantOTA started while brewing!");
        }
    });
    server.begin();

    wsServer.begin();
    wsServer.onEvent([](uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
        if (type != WStype_TEXT) return;
        JsonDocument doc;
        if (deserializeJson(doc, payload, len) != DeserializationError::Ok) return;
        const char* cmdRaw = doc["cmd"];
        if (cmdRaw && !g_uartPaused) {
            String cmd(cmdRaw);
            cmd.trim();
            cmd.toUpperCase();
            if (isAllowedCmd(cmd)) {
                Serial1.print(cmd);
                Serial1.print("\r\n");
            }
        }
    });

    ArduinoOTA.setHostname("espresso-c3");
    ArduinoOTA.onStart([]() {
        if (g_tf.isBrewing != 0) {
            Serial.println("[OTA] Rejected ArduinoOTA during brewing");
        }
    });
    ArduinoOTA.begin();
}

void printCliHelp() {
    Serial.println("Commands:");
    Serial.println("  help              - Show this help");
    Serial.println("  status            - Show Wi-Fi, OTA, telemetry & simulator status");
    Serial.println("  pins              - Show hardware pin mapping");
    Serial.println("  wifi <ssid> <pw>  - Save Wi-Fi credentials to NVS and reboot");
    Serial.println("  nas <up> [ver]    - Save NAS upload URL and optional version JSON URL");
    Serial.println("  txpwr <dBm>       - Set WiFi TX power (8.5|11|13|15|17|19.5)");
    Serial.println("  sim on|off        - Toggle built-in 25 Hz telemetry simulator");
    Serial.println("  shots             - List LittleFS recorded/pending shot files");
    Serial.println("  reboot            - Restart ESP32-C3");
}

void processCliLine(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line == "help") {
        printCliHelp();
    } else if (line == "status") {
        Serial.printf("FW: %s | WiFi: %s | RSSI: %d dBm | TX: %s dBm | IP: %s | AP: %s | Sim: %s\n",
                      FW_VERSION,
                      WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED",
                      WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0,
                      cfgTxPwr.c_str(),
                      WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : WiFi.softAPIP().toString().c_str(),
                      g_apActive ? AP_FALLBACK_SSID : "OFF",
                      g_simEnabled ? "ON" : "OFF");
        Serial.printf("Telemetry: t=%lu P=%.2f F=%.2f RPM=%.0f/%.0f V=%.2f B=%d S=%d E=%d\n",
                      static_cast<unsigned long>(g_tf.brewMs),
                      g_tf.press, g_tf.targetFlow, g_tf.rpm, g_tf.targetRpm,
                      g_tf.volt, g_tf.isBrewing, g_tf.step, g_tf.trip);
        Serial.printf("NAS up: %s | ver: %s\n", cfgNasUp.c_str(), cfgNasVer.c_str());
    } else if (line == "pins") {
        Serial.printf("BOOT0=GPIO%d, NRST=GPIO%d (idle INPUT), UART1_TX=GPIO%d, UART1_RX=GPIO%d\n",
                      PIN_STM32_BOOT0, PIN_STM32_NRST, PIN_UART1_TX, PIN_UART1_RX);
        Serial.println("Forbidden GPIOs untouched: 0, 1, 2, 8, 9, 20, 21");
    } else if (line.startsWith("wifi ")) {
        int sp1 = line.indexOf(' ');
        int sp2 = line.indexOf(' ', sp1 + 1);
        if (sp2 < 0) {
            Serial.println("Usage: wifi <ssid> <pass>");
            return;
        }
        String ssid = line.substring(sp1 + 1, sp2);
        String pass = line.substring(sp2 + 1);
        prefs.begin("espresso", false);
        prefs.putString("ssid", ssid);
        prefs.putString("pass", pass);
        prefs.end();
        Serial.printf("Saved Wi-Fi '%s' to NVS. Rebooting...\n", ssid.c_str());
        delay(300);
        ESP.restart();
    } else if (line.startsWith("nas ")) {
        String rest = line.substring(4);
        rest.trim();
        int sp = rest.indexOf(' ');
        String up = (sp < 0) ? rest : rest.substring(0, sp);
        String ver = (sp < 0) ? "" : rest.substring(sp + 1);
        ver.trim();
        prefs.begin("espresso", false);
        prefs.putString("nas_up", up);
        if (ver.length() > 0) prefs.putString("nas_ver", ver);
        prefs.end();
        cfgNasUp = up;
        if (ver.length() > 0) cfgNasVer = ver;
        Serial.printf("Saved NAS URLs: up=%s ver=%s\n", cfgNasUp.c_str(), cfgNasVer.c_str());
    } else if (line.startsWith("txpwr ")) {
        String val = line.substring(6);
        g_txPowerEnum = parseTxPower(val, cfgTxPwr);
        prefs.begin("espresso", false);
        prefs.putString("txpwr", cfgTxPwr);
        prefs.end();
        applyWifiRfSettings();
        Serial.printf("WiFi TX power set to %s dBm (saved to NVS)\n", cfgTxPwr.c_str());
    } else if (line == "sim on") {
        g_simEnabled = true;
        g_simStartMs = millis();
        broadcastInfo("Simulator ON (25 Hz)");
        Serial.println("Simulator ON");
    } else if (line == "sim off") {
        g_simEnabled = false;
        broadcastInfo("Simulator OFF");
        Serial.println("Simulator OFF");
    } else if (line == "shots") {
        File root = LittleFS.open("/");
        File f = root.openNextFile();
        int count = 0;
        while (f) {
            Serial.printf("  %s (%u bytes)\n", f.name(), static_cast<unsigned>(f.size()));
            count++;
            f.close();
            f = root.openNextFile();
        }
        if (count == 0) Serial.println("  (no shot files)");
    } else if (line == "reboot") {
        Serial.println("Rebooting...");
        delay(200);
        ESP.restart();
    } else {
        Serial.println("Unknown command. Type 'help'.");
    }
}

}  // namespace

void setup() {
    // 1. Disable Bluetooth immediately to reduce current spikes & RAM usage
    btStop();

    // 2. Initialize ONLY the 4 permitted GPIOs; keep NRST high-Z (INPUT)
    pinMode(PIN_STM32_BOOT0, OUTPUT);
    digitalWrite(PIN_STM32_BOOT0, LOW);
    pinMode(PIN_STM32_NRST, INPUT);

    // 3. USB-CDC Serial for CLI & debug (NEVER log to Serial1!)
    Serial.begin(115200);
    delay(300);
    Serial.printf("\n[BOOT] Espresso-C3 v%s starting...\n", FW_VERSION);

    // 4. UART1 to STM32 (115200 8N1)
    Serial1.begin(115200, SERIAL_8N1, PIN_UART1_RX, PIN_UART1_TX);

    // 5. LittleFS mount & seed default profiles if absent
    if (!LittleFS.begin(true)) {
        Serial.println("[FS] LittleFS mount failed!");
    } else {
        ensureDefaultProfiles();
    }

    // 6. Wi-Fi (8.5 dBm) or Fallback AP
    setupWiFi();

    // 7. Web Console + ElegantOTA + WebSocket :81 + ArduinoOTA
    setupWebAndOta();

    printCliHelp();
}

void loop() {
    server.handleClient();
    ElegantOTA.loop();
    wsServer.loop();
    ArduinoOTA.handle();

    // Confirm OTA rollback after 10s of stable Wi-Fi STA connection
    if (!g_otaRollbackConfirmed && WiFi.status() == WL_CONNECTED && g_wifiConnectedAtMs > 0) {
        if (millis() - g_wifiConnectedAtMs >= ROLLBACK_CONFIRM_DELAY_MS) {
            esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
            g_otaRollbackConfirmed = true;
            Serial.printf("[OTA] Rollback check mark valid: %s\n", esp_err_to_name(err));
        }
    }

    // USB-CDC CLI input
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            if (g_cliLine.length() > 0) {
                processCliLine(g_cliLine);
                g_cliLine = "";
            }
        } else if (g_cliLine.length() < 256) {
            g_cliLine += c;
        }
    }

    // Telemetry source: 20Hz Simulator or UART1
    if (g_simEnabled) {
        stepSimulator();
    } else if (!g_uartPaused) {
        while (Serial1.available()) {
            char c = static_cast<char>(Serial1.read());
            if (c == '\n') {
                g_uart1Line.trim();
                if (g_uart1Line.length() > 0) {
                    TelemetryFrame parsed;
                    if (parseTelemetryLine(g_uart1Line, parsed)) {
                        g_tf = parsed;
                        broadcastTelemetry(g_tf);
                        handleShotRecording(g_tf);
                        if (!g_profilesSynced && g_tf.isBrewing == 0 && g_tf.trip == 0) {
                            String msg;
                            syncProfilesToStm32(msg);
                        }
                    } else if (!handleEventLine(g_uart1Line)) {
                        Serial.printf("[STM32] %s\n", g_uart1Line.c_str());
                        broadcastInfo("STM32: " + g_uart1Line);
                    }
                }
                g_uart1Line = "";
            } else if (c != '\r' && g_uart1Line.length() < 220) {
                g_uart1Line += c;
            }
        }

        // Stale telemetry timeout (3s): clear active state if STM32 powered off
        if (g_tf.lastRxMs > 0 && (millis() - g_tf.lastRxMs > 3000) &&
            (g_tf.isBrewing != 0 || g_tf.press != 0.0f || g_tf.rpm != 0.0f)) {
            g_tf.isBrewing = 0;
            g_tf.press = 0.0f;
            g_tf.rpm = 0.0f;
            g_tf.targetRpm = 0.0f;
            g_tf.volt = 0.0f;
            g_tf.voltAct = 0.0f;
            if (g_shotRecording) {
                handleShotRecording(g_tf);
            }
        }
    }

    // Wi-Fi watchdog: 60s disconnected -> reconnect; 120s disconnected -> restart (reconnect or fallback AP)
    uint32_t now = millis();
    if (cfgSsid.length() > 0 && WiFi.getMode() != WIFI_AP) {
        if (WiFi.status() == WL_CONNECTED) {
            g_wifiDownSinceMs = 0;
        } else {
            if (g_wifiDownSinceMs == 0) {
                g_wifiDownSinceMs = now;
            } else {
                uint32_t downMs = now - g_wifiDownSinceMs;
                if (downMs >= 120000) {
                    Serial.println("[WIFI] Disconnected >120s, rebooting to recover or start setup AP...");
                    ESP.restart();
                } else if (downMs >= 60000 && (now - g_lastWifiReconnectMs >= 15000)) {
                    g_lastWifiReconnectMs = now;
                    Serial.printf("[WIFI] Disconnected %lus, calling WiFi.reconnect()...\n",
                                  static_cast<unsigned long>(downMs / 1000));
                    WiFi.reconnect();
                    applyWifiRfSettings();
                }
            }
        }
    }

    // Periodic offline shot retry (every 30s) & NAS OTA check (every 10 min)
    if (WiFi.status() == WL_CONNECTED && now - g_lastRetryUploadMs > 30000) {
        g_lastRetryUploadMs = now;
        retryPendingShots();
    }
    if (WiFi.status() == WL_CONNECTED && now - g_lastNasOtaCheckMs > 600000) {
        g_lastNasOtaCheckMs = now;
        checkNasOta();
    }
}
