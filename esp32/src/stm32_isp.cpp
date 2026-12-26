#include "stm32_isp.h"
#include <HTTPClient.h>
#include <LittleFS.h>
#include <WiFi.h>

namespace {

constexpr uint8_t AN3155_ACK  = 0x79;
constexpr uint8_t AN3155_NACK = 0x1F;
constexpr uint8_t CMD_GET     = 0x00;
constexpr uint8_t CMD_READ    = 0x11;
constexpr uint8_t CMD_WRITE   = 0x31;
constexpr uint8_t CMD_ERASE   = 0x43;
constexpr uint8_t CMD_EXT_ERASE = 0x44;

constexpr uint32_t STM32_FLASH_BASE = 0x08000000UL;
constexpr const char* TMP_FW_PATH = "/stm32_fw.bin";

void pulseReset() {
    pinMode(PIN_STM32_NRST, OUTPUT);
    digitalWrite(PIN_STM32_NRST, LOW);
    delay(80);
    pinMode(PIN_STM32_NRST, INPUT);  // Release to high-Z
}

void flushUart1Rx() {
    while (Serial1.available()) {
        Serial1.read();
    }
}

bool waitAck(uint32_t timeoutMs = 1000) {
    uint32_t start = millis();
    while (millis() - start < timeoutMs) {
        if (Serial1.available()) {
            int b = Serial1.read();
            if (b == AN3155_ACK) return true;
            if (b == AN3155_NACK) return false;
        }
        delay(1);
    }
    return false;
}

bool sendCmd(uint8_t cmd) {
    flushUart1Rx();
    uint8_t buf[2] = { cmd, static_cast<uint8_t>(cmd ^ 0xFF) };
    Serial1.write(buf, 2);
    Serial1.flush();
    return waitAck(1000);
}

bool sendAddress(uint32_t addr) {
    uint8_t buf[5];
    buf[0] = (addr >> 24) & 0xFF;
    buf[1] = (addr >> 16) & 0xFF;
    buf[2] = (addr >> 8) & 0xFF;
    buf[3] = addr & 0xFF;
    buf[4] = buf[0] ^ buf[1] ^ buf[2] ^ buf[3];
    Serial1.write(buf, 5);
    Serial1.flush();
    return waitAck(1000);
}

bool ispSync() {
    for (int attempt = 0; attempt < 5; ++attempt) {
        flushUart1Rx();
        Serial1.write(0x7F);
        Serial1.flush();
        if (waitAck(300)) {
            return true;
        }
        delay(50);
    }
    return false;
}

bool ispDetectEraseCmd(bool& useExtendedErase) {
    useExtendedErase = false;
    if (!sendCmd(CMD_GET)) return false;

    uint32_t start = millis();
    uint8_t len = 0;
    while (!Serial1.available()) {
        if (millis() - start > 500) return false;
        delay(1);
    }
    len = Serial1.read();  // N = number of bytes - 1 (excluding version? Actually N+1 bytes follow + ACK)
    uint8_t count = len + 1;
    for (uint8_t i = 0; i < count; ++i) {
        start = millis();
        while (!Serial1.available()) {
            if (millis() - start > 500) return false;
            delay(1);
        }
        uint8_t b = Serial1.read();
        if (i > 0 && b == CMD_EXT_ERASE) {
            useExtendedErase = true;
        }
    }
    return waitAck(500);
}

bool ispMassErase(bool useExtendedErase) {
    if (useExtendedErase) {
        if (!sendCmd(CMD_EXT_ERASE)) return false;
        // Global mass erase: 0xFF 0xFF + checksum (0x00)
        uint8_t buf[3] = { 0xFF, 0xFF, 0x00 };
        Serial1.write(buf, 3);
        Serial1.flush();
        return waitAck(15000);
    } else {
        if (!sendCmd(CMD_ERASE)) return false;
        // Global mass erase: 0xFF + checksum (0x00)
        uint8_t buf[2] = { 0xFF, 0x00 };
        Serial1.write(buf, 2);
        Serial1.flush();
        return waitAck(15000);
    }
}

bool ispWriteBlock(uint32_t addr, const uint8_t* data, size_t len) {
    if (len == 0 || len > 256) return false;
    if (!sendCmd(CMD_WRITE)) return false;
    if (!sendAddress(addr)) return false;

    uint8_t n = static_cast<uint8_t>(len - 1);
    uint8_t csum = n;
    Serial1.write(n);
    for (size_t i = 0; i < len; ++i) {
        csum ^= data[i];
    }
    Serial1.write(data, len);
    Serial1.write(csum);
    Serial1.flush();
    return waitAck(2000);
}

bool ispReadBlock(uint32_t addr, uint8_t* out, size_t len) {
    if (len == 0 || len > 256) return false;
    if (!sendCmd(CMD_READ)) return false;
    if (!sendAddress(addr)) return false;

    uint8_t n = static_cast<uint8_t>(len - 1);
    uint8_t buf[2] = { n, static_cast<uint8_t>(n ^ 0xFF) };
    Serial1.write(buf, 2);
    Serial1.flush();
    if (!waitAck(1000)) return false;

    size_t got = 0;
    uint32_t start = millis();
    while (got < len && (millis() - start < 2000)) {
        if (Serial1.available()) {
            out[got++] = static_cast<uint8_t>(Serial1.read());
        } else {
            delay(1);
        }
    }
    return got == len;
}

bool downloadFirmware(const String& url, size_t& outSize, String& errOut) {
    if (WiFi.status() != WL_CONNECTED) {
        errOut = "WiFi STA not connected";
        return false;
    }

    HTTPClient http;
    http.setTimeout(15000);
    if (!http.begin(url)) {
        errOut = "HTTP begin failed";
        return false;
    }
    int code = http.GET();
    if (code != HTTP_CODE_OK) {
        errOut = "HTTP GET failed: " + String(code);
        http.end();
        return false;
    }

    int contentLen = http.getSize();
    if (contentLen <= 0 || contentLen > 512 * 1024) {
        errOut = "Invalid firmware size: " + String(contentLen);
        http.end();
        return false;
    }

    LittleFS.remove(TMP_FW_PATH);
    File f = LittleFS.open(TMP_FW_PATH, FILE_WRITE);
    if (!f) {
        errOut = "Failed to open LittleFS temp file";
        http.end();
        return false;
    }

    WiFiClient* stream = http.getStreamPtr();
    uint8_t buf[1024];
    size_t total = 0;
    uint32_t lastData = millis();

    while (http.connected() && total < static_cast<size_t>(contentLen)) {
        size_t avail = stream->available();
        if (avail > 0) {
            size_t toRead = avail > sizeof(buf) ? sizeof(buf) : avail;
            int r = stream->readBytes(buf, toRead);
            if (r > 0) {
                size_t w = f.write(buf, r);
                if (w != static_cast<size_t>(r)) {
                    f.close();
                    http.end();
                    LittleFS.remove(TMP_FW_PATH);
                    errOut = "LittleFS write failed (wrote " + String(w) + "/" + String(r) + ")";
                    return false;
                }
                total += r;
                lastData = millis();
            }
        } else {
            if (millis() - lastData > 10000) {
                f.close();
                http.end();
                errOut = "Download timeout";
                return false;
            }
            delay(1);
        }
    }
    f.flush();
    size_t writtenSize = f.size();
    f.close();
    http.end();

    if (total != static_cast<size_t>(contentLen) || writtenSize != static_cast<size_t>(contentLen)) {
        LittleFS.remove(TMP_FW_PATH);
        errOut = "Incomplete download (rx=" + String(total) + ", fs=" + String(writtenSize) + ", exp=" + String(contentLen) + ")";
        return false;
    }
    outSize = total;
    return true;
}

void exitBootloaderToNormal() {
    digitalWrite(PIN_STM32_BOOT0, LOW);
    delay(10);
    pulseReset();
    Serial1.end();
    Serial1.begin(115200, SERIAL_8N1, PIN_UART1_RX, PIN_UART1_TX);
}

}  // namespace

bool stm32IspCheckSafety(const TelemetryFrame& tf, String& errOut) {
    if (tf.isBrewing != 0) {
        errOut = "Safety interlock: BREW != 0";
        return false;
    }
    if (tf.press >= 0.5f) {
        errOut = "Safety interlock: P >= 0.5 Bar";
        return false;
    }
    if (tf.rpm != 0.0f) {
        errOut = "Safety interlock: RPM != 0";
        return false;
    }
    return true;
}

IspResult stm32IspFlashFromFile(const char* path, size_t expectedSize, const TelemetryFrame& tf,
                                IspProgressCb progressCb, bool removeAfter) {
    IspResult res;
    String err;
    if (!stm32IspCheckSafety(tf, err)) {
        res.message = err;
        return res;
    }

    File f = LittleFS.open(path, FILE_READ);
    if (!f) {
        res.message = "Missing staged firmware file";
        return res;
    }
    size_t fwSize = f.size();
    if (fwSize == 0 || (expectedSize > 0 && fwSize != expectedSize)) {
        f.close();
        res.message = "LittleFS file size mismatch (" + String(fwSize) + "/" + String(expectedSize) + ")";
        return res;
    }

    // Enter STM32 UART ISP Bootloader
    digitalWrite(PIN_STM32_BOOT0, HIGH);
    delay(10);
    pulseReset();
    delay(50);

    Serial1.end();
    Serial1.begin(115200, SERIAL_8E1, PIN_UART1_RX, PIN_UART1_TX);

    if (!ispSync()) {
        f.close();
        exitBootloaderToNormal();
        res.message = "AN3155 sync (0x7F -> 0x79) failed";
        return res;
    }

    bool useExtErase = false;
    if (!ispDetectEraseCmd(useExtErase)) {
        f.close();
        exitBootloaderToNormal();
        res.message = "AN3155 GET command failed";
        return res;
    }

    if (progressCb) progressCb(5, "Erasing STM32...");
    if (!ispMassErase(useExtErase)) {
        f.close();
        exitBootloaderToNormal();
        res.message = "AN3155 mass erase failed";
        return res;
    }

    uint8_t writeBuf[256];
    uint8_t readBuf[256];
    uint32_t offset = 0;
    int lastReportedPct = 5;

    while (offset < fwSize) {
        yield();
        size_t chunk = fwSize - offset;
        if (chunk > 256) chunk = 256;

        size_t rd = f.read(writeBuf, chunk);
        if (rd != chunk) {
            size_t fsz = f.size();
            f.close();
            exitBootloaderToNormal();
            res.message = "LittleFS read error at " + String(offset) + " (rd=" + String(rd) + "/" + String(chunk) + ", size=" + String(fsz) + ")";
            return res;
        }

        // Pad to 4-byte alignment if tail is unaligned
        size_t padded = (chunk + 3) & ~static_cast<size_t>(3);
        for (size_t i = chunk; i < padded; ++i) {
            writeBuf[i] = 0xFF;
        }

        if (!ispWriteBlock(STM32_FLASH_BASE + offset, writeBuf, padded)) {
            f.close();
            exitBootloaderToNormal();
            res.message = "Write failed at 0x" + String(STM32_FLASH_BASE + offset, HEX);
            return res;
        }

        if (!ispReadBlock(STM32_FLASH_BASE + offset, readBuf, padded) ||
            memcmp(writeBuf, readBuf, padded) != 0) {
            f.close();
            exitBootloaderToNormal();
            res.message = "Verify failed at 0x" + String(STM32_FLASH_BASE + offset, HEX);
            return res;
        }

        offset += chunk;
        int pct = 10 + static_cast<int>((offset * 90ULL) / fwSize);
        if (pct >= lastReportedPct + 10 || offset >= fwSize) {
            lastReportedPct = pct;
            if (progressCb) progressCb(pct, "Writing & verifying");
        }
    }

    f.close();
    if (removeAfter) LittleFS.remove(path);
    exitBootloaderToNormal();

    res.ok = true;
    res.bytesFlashed = fwSize;
    res.message = "Flashed and verified " + String(fwSize) + " bytes";
    return res;
}

IspResult stm32IspFlashFromUrl(const String& url, const TelemetryFrame& tf, IspProgressCb progressCb) {
    IspResult res;
    String err;
    if (!stm32IspCheckSafety(tf, err)) {
        res.message = err;
        return res;
    }

    if (progressCb) progressCb(0, "Downloading...");
    size_t fwSize = 0;
    if (!downloadFirmware(url, fwSize, err)) {
        res.message = err;
        return res;
    }

    return stm32IspFlashFromFile(TMP_FW_PATH, fwSize, tf, progressCb, true);
}
