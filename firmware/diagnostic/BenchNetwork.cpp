#include "BenchNetwork.h"
#include <esp_mac.h>
#include <sys/time.h>
#include <time.h>
#ifdef BENCH_ESPHOME
#include "esphome/core/defines.h"
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#include <esp_netif.h>
#include <esp_wifi.h>
#endif
#else
#include <WiFi.h>
#include <esp_wifi.h>
#endif

namespace bench {
namespace {
constexpr char timeZone[] = "CET-1CEST,M3.5.0,M10.5.0/3";
constexpr uint32_t linkTimeoutMs = 30000;
bool labSeen = false, pcSeen = false, programRunning = false;
uint32_t lastLabAt = 0, lastPcAt = 0;
WifiScan scan;
#ifndef BENCH_ESPHOME
bool apStarted = false;
wifi_mode_t modeBeforeScan = WIFI_MODE_NULL;
uint32_t scanStartedAt = 0;
#endif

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
#ifdef BENCH_ESPHOME
    // ESPHome configures Wi-Fi, AP and SNTP. Never start a second Wi-Fi stack.
    (void) settings;
#else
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
#endif
}

const WifiScan &wifiScan() { return scan; }

#ifdef BENCH_ESPHOME
void readStationWifi(NetworkSettings &settings) {
    const auto station = esphome::wifi::global_wifi_component->get_sta();
    snprintf(settings.ssid, sizeof(settings.ssid), "%s", station.get_ssid().c_str());
    snprintf(settings.password, sizeof(settings.password), "%s", station.get_password().c_str());
}

bool saveStationWifi(const NetworkSettings &settings) {
    const size_t length = strlen(settings.password);
    if (!settings.ssid[0] || (length != 0 && length < 8)) return false;
    auto *wifi = esphome::wifi::global_wifi_component;
    const auto previous = wifi->get_sta();
    if (strcmp(previous.get_ssid().c_str(), settings.ssid) == 0 &&
        strcmp(previous.get_password().c_str(), settings.password) == 0) return true;
    wifi->save_wifi_sta(settings.ssid, settings.password);
    if (wifi->is_connected()) esp_wifi_disconnect();
    return true;
}

void startWifiScan() {
    // Reuse the native scan, which also supplies the captive portal. Starting
    // a second scan here would take over ESPHome's connection state machine.
    const auto &nativeResults = esphome::wifi::global_wifi_component->get_scan_result();
    scan.count = 0;
    for (const auto &result : nativeResults) {
        const auto ssid = result.get_ssid();
        if (result.get_is_hidden() || ssid.empty()) continue;
        bool seen = false;
        for (uint8_t index = 0; index < scan.count; ++index) {
            if (scan.networks[index].ssid == ssid.c_str()) seen = true;
        }
        if (!seen) scan.networks[scan.count++] = {String(ssid.c_str()), result.get_rssi()};
        if (scan.count == WifiScan::capacity) break;
    }
    scan.state = scan.count ? WifiScan::State::Complete : WifiScan::State::Failed;
}
#else
void startWifiScan() {
    if (scan.state == WifiScan::State::Running) return;
    scan.count = 0;
    scan.state = WifiScan::State::Running;
    scanStartedAt = millis();
    modeBeforeScan = WiFi.getMode();
    WiFi.persistent(false);
    if (!(modeBeforeScan & WIFI_STA) &&
        !WiFi.mode(modeBeforeScan == WIFI_AP ? WIFI_AP_STA : WIFI_STA)) {
        scan.state = WifiScan::State::Failed;
        return;
    }
    if (WiFi.scanNetworks(true, false, true, 280) == WIFI_SCAN_FAILED) {
        scan.state = WifiScan::State::Failed;
        if (WiFi.getMode() != modeBeforeScan) WiFi.mode(modeBeforeScan);
    }
}

void serviceWifiScan() {
    if (scan.state != WifiScan::State::Running) return;
    const int16_t found = WiFi.scanComplete();
    if (found == WIFI_SCAN_RUNNING && uint32_t(millis() - scanStartedAt) < 12000) return;
    for (int16_t i = 0; i < found && i < 256 && scan.count < WifiScan::capacity; ++i) {
        const String ssid = WiFi.SSID(i);
        if (!ssid.length()) continue;
        bool usable = true;
        for (size_t byte = 0; byte < ssid.length(); ++byte) {
            const auto code = static_cast<unsigned char>(ssid[byte]);
            if (code < 32 || code == 127) usable = false;
        }
        if (!usable) continue;
        bool seen = false;
        for (uint8_t index = 0; index < scan.count; ++index) {
            if (scan.networks[index].ssid == ssid) seen = true;
        }
        if (!seen) scan.networks[scan.count++] = {ssid, WiFi.RSSI(i)};
    }
    scan.state = found >= 0 ? WifiScan::State::Complete : WifiScan::State::Failed;
    if (found == WIFI_SCAN_RUNNING) esp_wifi_scan_stop();
    WiFi.scanDelete();
    if (WiFi.getMode() != modeBeforeScan) WiFi.mode(modeBeforeScan);
}
#endif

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
#ifdef BENCH_ESPHOME
#ifdef USE_WIFI
    auto interfaceIp = [](const char *key) -> String {
        auto *netif = esp_netif_get_handle_from_ifkey(key);
        esp_netif_ip_info_t info{};
        if (!netif || !esp_netif_is_netif_up(netif) ||
            esp_netif_get_ip_info(netif, &info) != ESP_OK || !info.ip.addr) return {};
        char ip[16];
        snprintf(ip, sizeof(ip), IPSTR, IP2STR(&info.ip));
        return String(ip);
    };
    wifi_ap_record_t station{};
    state.wifiConnected = esp_wifi_sta_get_ap_info(&station) == ESP_OK;
    if (state.wifiConnected) state.staIp = interfaceIp("WIFI_STA_DEF");
    state.apIp = interfaceIp("WIFI_AP_DEF");
    state.apStarted = !state.apIp.isEmpty();
    wifi_sta_list_t clients{};
    state.apHasClients = state.apStarted && esp_wifi_ap_get_sta_list(&clients) == ESP_OK && clients.num != 0;
#endif
#else
    state.wifiConnected = (WiFi.getMode() & WIFI_STA) && WiFi.status() == WL_CONNECTED;
    state.apStarted = apStarted;
    state.apHasClients = apStarted && WiFi.softAPgetStationNum() != 0;
    if (state.wifiConnected) state.staIp = WiFi.localIP().toString();
    if (state.apStarted) state.apIp = WiFi.softAPIP().toString();
#endif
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
    static const String staMac = macAddress(ESP_MAC_WIFI_STA);
    static const String apMac = macAddress(ESP_MAC_WIFI_SOFTAP);
    state.staMac = staMac;
    state.apMac = apMac;
    return state;
}
}
