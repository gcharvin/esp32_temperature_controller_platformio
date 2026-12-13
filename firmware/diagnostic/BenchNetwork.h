#pragma once
#include <Arduino.h>

namespace bench {
struct NetworkSettings {
    char ssid[33]{};
    char password[64]{};
    char apSsid[33] = "LabController";
    char apPassword[64]{};
    uint32_t baud = 115200;
    uint8_t framing = 0;
    uint8_t apEnabled = 0;
    uint8_t apChannel = 1;
    uint8_t mqttEnabled = 0;
};

struct NetworkStatus {
    bool wifiConnected = false;
    bool apStarted = false;
    bool apHasClients = false;
    bool labLinked = false;
    bool pcLinked = false;
    bool programRunning = false;
    String clock;
    String staIp;
    String apIp;
    String staMac;
    String apMac;
};

struct WifiAccessPoint {
    String ssid;
    int32_t rssi;
};

struct WifiScan {
    enum class State { Idle, Running, Complete, Failed };
    static constexpr uint8_t capacity = 12;
    State state = State::Idle;
    uint8_t count = 0;
    WifiAccessPoint networks[capacity];
};

constexpr uint32_t serialRates[] = {9600, 19200, 38400, 57600, 115200, 230400};
constexpr const char *serialFrames[] = {"8N1", "8E1", "8O1", "8N2"};
constexpr uint32_t serialFrameCodes[] = {SERIAL_8N1, SERIAL_8E1, SERIAL_8O1, SERIAL_8N2};
constexpr int serialRateCount = sizeof(serialRates) / sizeof(*serialRates);
constexpr int serialFrameCount = sizeof(serialFrames) / sizeof(*serialFrames);

void beginNetwork(const NetworkSettings &settings);
void serviceSerial(void (*extraCommand)(const char *));
bool acquisitionProgramRunning();
NetworkStatus readNetworkStatus();
const WifiScan &wifiScan();
void startWifiScan();
void serviceWifiScan();
bool validNetworkSettings(const NetworkSettings &settings);
#ifdef BENCH_ESPHOME
void readStationWifi(NetworkSettings &settings);
bool saveStationWifi(const NetworkSettings &settings);
#endif
}
