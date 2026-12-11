#include "wifiDiag.h"

#include <Arduino.h>
#include <WiFi.h>
#include <time.h>

#define WIFIDIAG_MAX_EVENTS 30
#define WIFIDIAG_LINE_LEN 112
#define WIFIDIAG_PERIOD_MS 60000UL

static portMUX_TYPE diagMux = portMUX_INITIALIZER_UNLOCKED;

// Ring buffer of formatted event lines (periodic RSSI lines are not stored here, only the last one)
static char events[WIFIDIAG_MAX_EVENTS][WIFIDIAG_LINE_LEN];
static uint8_t evHead = 0;  // next slot to write
static uint8_t evCount = 0;
static char lastPeriodic[WIFIDIAG_LINE_LEN] = "";

static uint32_t dropCount = 0;       // real connection losses (connected -> disconnected)
static uint32_t retryFailCount = 0;  // disconnect events received while already disconnected
static bool linkUp = false;
static uint32_t downSinceMs = 0;
static int lastRssi = 0;
static unsigned long lastPeriodicMs = 0;
static bool begun = false;

// "HH:MM:SS" local time if synced, otherwise "up <s>s"
static void formatStamp(char* out, size_t size)
{
    struct tm tm;
    if (getLocalTime(&tm, 0)) {
        snprintf(out, size, "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
    } else {
        snprintf(out, size, "up %lus", (unsigned long)(millis() / 1000));
    }
}

static void bssidToStr(const uint8_t* b, char* out, size_t size)
{
    snprintf(out, size, "%02X:%02X:%02X:%02X:%02X:%02X", b[0], b[1], b[2], b[3], b[4], b[5]);
}

// Prints the line to Serial and, if store is true, adds it to the ring buffer
static void logLine(bool store, const char* fmt, ...)
{
    char stamp[24];
    formatStamp(stamp, sizeof(stamp));
    char msg[WIFIDIAG_LINE_LEN - 24];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    char line[WIFIDIAG_LINE_LEN];
    snprintf(line, sizeof(line), "%s %s", stamp, msg);
    Serial.printf("[WIFIDIAG] %s\n", line);

    portENTER_CRITICAL(&diagMux);
    if (store) {
        strlcpy(events[evHead], line, WIFIDIAG_LINE_LEN);
        evHead = (evHead + 1) % WIFIDIAG_MAX_EVENTS;
        if (evCount < WIFIDIAG_MAX_EVENTS) evCount++;
    } else {
        strlcpy(lastPeriodic, line, WIFIDIAG_LINE_LEN);
    }
    portEXIT_CRITICAL(&diagMux);
}

static void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info)
{
    switch (event) {
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: {
        uint8_t reason = info.wifi_sta_disconnected.reason;
        const char* name = WiFi.disconnectReasonName((wifi_err_reason_t)reason);
        if (linkUp) {
            linkUp = false;
            downSinceMs = millis();
            dropCount++;
            logLine(true, "DISCONNECTED #%lu reason=%u (%s) lastRSSI=%d dBm", (unsigned long)dropCount, reason,
                    name, lastRssi);
        } else {
            retryFailCount++;
            logLine(true, "RETRY FAILED reason=%u (%s) down for %lus", reason, name,
                    (unsigned long)((millis() - downSinceMs) / 1000));
        }
        break;
    }
    case ARDUINO_EVENT_WIFI_STA_CONNECTED: {
        char bssid[18];
        bssidToStr(info.wifi_sta_connected.bssid, bssid, sizeof(bssid));
        logLine(true, "ASSOCIATED bssid=%s channel=%u", bssid, info.wifi_sta_connected.channel);
        break;
    }
    case ARDUINO_EVENT_WIFI_STA_GOT_IP: {
        lastRssi = WiFi.RSSI();
        unsigned long downS = 0;
        if (!linkUp) {
            downS = (millis() - downSinceMs) / 1000;
        }
        bool wasDown = !linkUp && dropCount > 0;
        linkUp = true;
        IPAddress ip(info.got_ip.ip_info.ip.addr);
        if (wasDown) {
            logLine(true, "GOT IP %s rssi=%d dBm, was down %lus", ip.toString().c_str(), lastRssi, downS);
        } else {
            logLine(true, "GOT IP %s rssi=%d dBm", ip.toString().c_str(), lastRssi);
        }
        break;
    }
    default:
        break;
    }
}

void wifiDiagBegin()
{
    if (begun) return;
    begun = true;
    downSinceMs = millis();
    WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_CONNECTED);
    WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_GOT_IP);
}

void wifiDiagLoop()
{
    if (!begun || WiFi.status() != WL_CONNECTED) return;
    unsigned long now = millis();
    if (lastPeriodicMs != 0 && now - lastPeriodicMs < WIFIDIAG_PERIOD_MS) return;
    lastPeriodicMs = now;

    lastRssi = WiFi.RSSI();
    char bssid[18];
    bssidToStr(WiFi.BSSID() ? WiFi.BSSID() : (const uint8_t*)"\0\0\0\0\0\0", bssid, sizeof(bssid));
    logLine(false, "STATUS rssi=%d dBm channel=%d bssid=%s", lastRssi, WiFi.channel(), bssid);
}

size_t wifiDiagReport(char* buf, size_t size)
{
    size_t n = 0;
    bool connected = WiFi.status() == WL_CONNECTED;
    char bssid[18] = "-";
    if (connected && WiFi.BSSID()) bssidToStr(WiFi.BSSID(), bssid, sizeof(bssid));

    portENTER_CRITICAL(&diagMux);
    uint32_t drops = dropCount, retries = retryFailCount;
    portEXIT_CRITICAL(&diagMux);

    n += snprintf(buf + n, size - n, "Wifi diagnostics\n");
    n += snprintf(buf + n, size - n, "Connected: %s\n", connected ? "yes" : "no");
    if (connected) {
        n += snprintf(buf + n, size - n, "RSSI: %d dBm\nChannel: %d\nBSSID: %s\n", WiFi.RSSI(), WiFi.channel(),
                      bssid);
    } else {
        n += snprintf(buf + n, size - n, "Status code: %d\nDown for: %lus\n", (int)WiFi.status(),
                      (unsigned long)((millis() - downSinceMs) / 1000));
    }
    n += snprintf(buf + n, size - n, "Uptime: %lus\n", (unsigned long)(millis() / 1000));
    n += snprintf(buf + n, size - n, "Total disconnections: %lu\nFailed retries: %lu\n", (unsigned long)drops,
                  (unsigned long)retries);
    if (n >= size) return size - 1;

    portENTER_CRITICAL(&diagMux);
    n += snprintf(buf + n, size - n, "Last status: %s\n\nEvents (oldest first):\n",
                  lastPeriodic[0] ? lastPeriodic : "-");
    for (uint8_t i = 0; i < evCount && n < size; i++) {
        uint8_t idx = (evHead + WIFIDIAG_MAX_EVENTS - evCount + i) % WIFIDIAG_MAX_EVENTS;
        n += snprintf(buf + n, size - n, "%s\n", events[idx]);
    }
    portEXIT_CRITICAL(&diagMux);
    if (n >= size) n = size - 1;
    return n;
}
