#include "BenchDisplay.h"
#include "BenchHeat.h"
#include "BenchAdc.h"
#include "BenchNetwork.h"
#include <Preferences.h>
#include <Wire.h>

namespace {
bench::BenchDisplay display;
temperature::Settings settings;
bench::NetworkSettings networkSettings, savedNetworkSettings;
bench::NetworkStatus networkStatus;
Preferences preferences;
constexpr char settingsKey[] = "settings-v1";
constexpr char gainsKey[] = "pid-before-v1";
constexpr char networkKey[] = "network-v1";
constexpr uint32_t startupDelayMs = 1000;
bool storageFault = false, startupPending = false;
const char *networkNotice = nullptr;
float ambientC = NAN;
uint32_t lastAmbientAt = 0;

struct Gains { float kp, ki, kd; };

bool savePreviousGains() {
    const Gains gains{settings.kp, settings.ki, settings.kd};
    return preferences.putBytes(gainsKey, &gains, sizeof(gains)) == sizeof(gains);
}

const char *restorePreviousGains() {
    if (!preferences.isKey(gainsKey)) return "No saved PID gains";
    Gains gains;
    if (preferences.getBytes(gainsKey, &gains, sizeof(gains)) != sizeof(gains) ||
        !isfinite(gains.kp) || !isfinite(gains.ki) || !isfinite(gains.kd) ||
        gains.kp < 0 || gains.kp > 20 || gains.ki < 0 || gains.ki > 2 || gains.kd < 0 || gains.kd > 10) {
        return "Invalid PID backup";
    }
    temperature::Settings restored = settings;
    restored.kp = gains.kp;
    restored.ki = gains.ki;
    restored.kd = gains.kd;
    if (preferences.putBytes(settingsKey, &restored, sizeof(restored)) != sizeof(restored)) {
        return "PID restore failed";
    }
    settings = restored;
    return "PID gains restored";
}

void sampleAmbient(uint32_t now) {
    if (uint32_t(now - lastAmbientAt) < 1000) return;
    lastAmbientAt = now;
    uint16_t raw = 0;
    ambientC = bench::readRegister(0x48, 0, raw) ? bench::signedAdc(raw) / 128.0f : NAN;
}

bool loadSettings() {
    if (!preferences.begin("pid-bench", false)) return false;
    if (!preferences.isKey(settingsKey)) return true;

    temperature::Settings saved;
    if (preferences.getBytes(settingsKey, &saved, sizeof(saved)) != sizeof(saved) ||
        saved.enabled > 1) return false;
    settings = saved;
    return true;
}

bool loadNetworkSettings() {
    if (!preferences.isKey(networkKey)) return true;
    bench::NetworkSettings saved;
    if (preferences.getBytes(networkKey, &saved, sizeof(saved)) != sizeof(saved) ||
        !bench::validNetworkSettings(saved)) return false;
    networkSettings = saved;
    savedNetworkSettings = saved;
    return true;
}

}

constexpr bench::BenchDisplay::Field bench::BenchDisplay::fields_[];

void setup() {
    bench::beginHeat();
    Wire.begin(21, 22, 100000);
    Wire.setTimeOut(10);
    display.begin();
    storageFault = !loadSettings();
    if (storageFault) settings.enabled = 0;
    if (!loadNetworkSettings()) networkNotice = "Network read failed";
    Serial.begin(networkSettings.baud, bench::serialFrameCodes[networkSettings.framing]);
    bench::beginNetwork(networkSettings);
    startupPending = settings.enabled == 1;
    Serial.printf("PID bench ready Heating enable=%s Tmax=%.1f %s\n",
                  settings.enabled ? "ON" : "OFF", settings.maxTemperature,
                  storageFault ? "Control save failed" : "");
}

void loop() {
    const uint32_t now = millis();
    const bool sampleDue = bench::serviceHeat(now);
    bench::serviceSerial();
    const bool wasEnabled = settings.enabled == 1;
    auto command = display.update(now, bench::heatStatus(), settings, networkSettings);
    if (command != bench::HeatCommand::None) startupPending = false;
    if (command == bench::HeatCommand::Trial && !savePreviousGains()) {
        display.showNotice("PID backup failed");
        Serial.println("TUNE ERROR PID backup failed");
        command = bench::HeatCommand::None;
    }
    bench::commandHeat(command);
    if (display.takeRestoreGains()) {
        startupPending = false;
        bench::commandHeat(bench::HeatCommand::Stop);
        const char *result = restorePreviousGains();
        display.showNotice(result);
        Serial.println(result);
    }

    if (display.takeControlChange()) {
        bench::pauseHeatOutput();
        const bool enableChanged = wasEnabled != (settings.enabled == 1);
        if (enableChanged) {
            startupPending = false;
            bench::commandHeat(bench::HeatCommand::Stop);
        }
        storageFault = preferences.putBytes(settingsKey, &settings, sizeof(settings)) != sizeof(settings);
        if (storageFault) {
            settings.enabled = 0;
            startupPending = false;
            bench::commandHeat(bench::HeatCommand::Stop);
            Serial.println("Control settings not saved");
        } else if (enableChanged && settings.enabled) {
            bench::commandHeat(bench::HeatCommand::Start);
        }
    }
    if (display.takeNetworkChange()) {
        bench::pauseHeatOutput();
        if (preferences.putBytes(networkKey, &networkSettings, sizeof(networkSettings)) == sizeof(networkSettings)) {
            savedNetworkSettings = networkSettings;
            networkNotice = "Restart to apply";
        } else {
            networkSettings = savedNetworkSettings;
            networkNotice = "Network save failed";
        }
    }
    if (sampleDue) {
        if (startupPending && now >= startupDelayMs) {
            startupPending = false;
            bench::commandHeat(bench::HeatCommand::Start);
        }
        bench::sampleHeat(now, settings);
        sampleAmbient(now);
        networkStatus = bench::readNetworkStatus();
        display.render(now, bench::heatStatus(), settings, networkStatus, ambientC, storageFault, networkNotice);
        bench::applyHeat();
    }
    delay(1);
}
