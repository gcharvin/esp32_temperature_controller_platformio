#include "BenchNetwork.h"
#include <WiFi.h>
#include <esp_mac.h>
#include <sys/time.h>
#include <time.h>

namespace bench {
namespace {
bool apStarted = false;
constexpr char timeZone[] = "CET-1CEST,M3.5.0,M10.5.0/3";
constexpr uint32_t linkTimeoutMs = 30000;
bool labSeen = false, pcSeen = false, programRunning = false;
uint32_t lastLabAt = 0, lastPcAt = 0;

void handleSerialLine(const char *line, void (*extraCommand)(const char *)) {
    if (strcmp(line, "LINK LAB") == 0) {
        labSeen = true;
        lastLabAt = millis();
    } else if (strcmp(line, "LINK USB") == 0) {
        labSeen = false;
    } else if (strcmp(line, "LINK PC") == 0) {
        pcSeen = true;
        lastPcAt = millis();
    } else if (strcmp(line, "LINK PC OFF") == 0) {
        pcSeen = false;
    } else if (strcmp(line, "PROGRAM START") == 0) {
        programRunning = true;
    } else if (strcmp(line, "PROGRAM STOP") == 0) {
        programRunning = false;
    } else if (strncmp(line, "TIME ", 5) == 0) {
        char *end = nullptr;
        const auto epoch = strtoll(line + 5, &end, 10);
        const time_t seconds = static_cast<time_t>(epoch);
        if (*end == 0 && epoch >= 1704067200LL && seconds == epoch) {
            const timeval timestamp = {seconds, 0};
            settimeofday(&timestamp, nullptr);
        }
    } else if (line[0] == '{' || strcmp(line, "FLASH PREPARE") == 0) {
        extraCommand(line);
    }
}

String macAddress(esp_mac_type_t interface) {
    uint8_t mac[6];
    if (esp_read_mac(mac, interface) != ESP_OK) return "--";
    char address[18];
    snprintf(address, sizeof(address), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return String(address);
}
}

bool validNetworkSettings(const NetworkSettings &settings) {
    bool baudSupported = false;
    for (const uint32_t baud : serialRates) baudSupported |= settings.baud == baud;
    return baudSupported && settings.framing < serialFrameCount &&
           settings.apEnabled <= 1 && settings.mqttEnabled <= 1 &&
           settings.apChannel >= 1 && settings.apChannel <= 11 &&
           settings.ssid[sizeof(settings.ssid) - 1] == 0 &&
           settings.password[sizeof(settings.password) - 1] == 0 &&
           settings.apSsid[sizeof(settings.apSsid) - 1] == 0 &&
           settings.apPassword[sizeof(settings.apPassword) - 1] == 0;
}

void beginNetwork(const NetworkSettings &settings) {
    setenv("TZ", timeZone, 1);
    tzset();
    const bool station = settings.ssid[0];
    const bool accessPoint = settings.apEnabled && settings.apSsid[0] &&
                             strlen(settings.apPassword) >= 8;
    if (settings.apEnabled && !accessPoint) Serial.println("AP needs SSID and 8+ char password");
    if (!station && !accessPoint) return;

    WiFi.persistent(false);
    if (!WiFi.mode(station && accessPoint ? WIFI_AP_STA : station ? WIFI_STA : WIFI_AP)) {
        Serial.println("WiFi init failed");
        return;
    }
    if (accessPoint) {
        apStarted = WiFi.softAP(settings.apSsid, settings.apPassword, settings.apChannel);
        if (!apStarted) Serial.println("AP start failed");
    }
    if (station) {
        WiFi.setAutoReconnect(true);
        WiFi.begin(settings.ssid, settings.password);
        configTzTime(timeZone, "pool.ntp.org");
    }
}

void serviceSerial(void (*extraCommand)(const char *)) {
    static char line[384]{};
    static size_t length = 0;
    static bool overflow = false;
    for (int i = 0; i < 64 && Serial.available(); ++i) {
        const char byte = char(Serial.read());
        if (byte == '\r') continue;
        if (byte == '\n') {
            line[length] = 0;
            if (!overflow) handleSerialLine(line, extraCommand);
            length = 0;
            overflow = false;
        } else if (!overflow) {
            if (length == sizeof(line) - 1) overflow = true;
            else line[length++] = byte;
        }
    }
}

bool acquisitionProgramRunning() { return programRunning; }

NetworkStatus readNetworkStatus() {
    NetworkStatus state;
    state.wifiConnected = (WiFi.getMode() & WIFI_STA) && WiFi.status() == WL_CONNECTED;
    state.apStarted = apStarted;
    state.apHasClients = apStarted && WiFi.softAPgetStationNum() != 0;
    const uint32_t uptime = millis();
    state.labLinked = labSeen && uint32_t(uptime - lastLabAt) < linkTimeoutMs;
    state.pcLinked = pcSeen && uint32_t(uptime - lastPcAt) < linkTimeoutMs;
    if (!state.labLinked) labSeen = false;
    if (!state.pcLinked) pcSeen = false;
    state.programRunning = programRunning;
    const time_t now = time(nullptr);
    if (now >= 1704067200LL) {
        tm local;
        char formatted[6];
        if (localtime_r(&now, &local) && strftime(formatted, sizeof(formatted), "%H:%M", &local)) {
            state.clock = formatted;
        }
    }
    if (state.wifiConnected) state.staIp = WiFi.localIP().toString();
    if (state.apStarted) state.apIp = WiFi.softAPIP().toString();
    static const String staMac = macAddress(ESP_MAC_WIFI_STA);
    static const String apMac = macAddress(ESP_MAC_WIFI_SOFTAP);
    state.staMac = staMac;
    state.apMac = apMac;
    return state;
}
}
