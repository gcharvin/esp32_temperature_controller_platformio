#include "BenchDisplay.h"
#include "BenchHeat.h"
#include "BenchAdc.h"
#include "BenchNetwork.h"
#include "BenchPc.h"
#include <Preferences.h>
#include <Wire.h>

namespace {
bench::BenchDisplay display;
temperature::Settings settings;
bench::NetworkSettings networkSettings, savedNetworkSettings;
bench::NetworkStatus networkStatus;
Preferences preferences;
constexpr char settingsKey[] = "settings-v1";
constexpr char backlightKey[] = "lcd-light";
constexpr char gainsKey[] = "pid-before-v1";
constexpr char networkKey[] = "network-v1";
constexpr uint32_t startupDelayMs = 1000;
bool storageFault = false, startupPending = false;
bool backlightEnabled = true;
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

void commandFromPc(bench::HeatCommand command) {
    startupPending = false;
    bench::commandHeat(command);
}

bool saveControl(const temperature::Settings &next, bool wasEnabled) {
    const bool enableChanged = bool(next.enabled) != wasEnabled;
    bench::pauseHeatOutput();
    if (enableChanged) commandFromPc(bench::HeatCommand::Stop);
    storageFault = preferences.putBytes(settingsKey, &next, sizeof(next)) != sizeof(next);
    if (storageFault) {
        settings.enabled = 0;
        commandFromPc(bench::HeatCommand::Stop);
        Serial.println("Control settings not saved");
        return false;
    }
    settings = next;
    if (enableChanged && settings.enabled) commandFromPc(bench::HeatCommand::Start);
    return true;
}

bool saveControlFromPc(const temperature::Settings &next) {
    return saveControl(next, settings.enabled);
}

bool saveBacklight(bool enabled) {
    if (enabled == backlightEnabled) return true;
    bench::pauseHeatOutput();
    if (preferences.putBool(backlightKey, enabled) != 1) return false;
    backlightEnabled = enabled;
    display.setBacklight(enabled);
    return true;
}

bool saveNetwork(const bench::NetworkSettings &next) {
    bench::pauseHeatOutput();
    if (preferences.putBytes(networkKey, &next, sizeof(next)) != sizeof(next)) {
        networkSettings = savedNetworkSettings;
        networkNotice = "Network save failed";
        return false;
    }
    networkSettings = savedNetworkSettings = next;
    networkNotice = "Restart to apply";
    return true;
}

void handlePcLine(const char *line) {
    bench::handlePcLine(line, {settings, networkSettings, networkStatus, ambientC,
                              storageFault, networkNotice, backlightEnabled,
                              saveControlFromPc, saveNetwork, saveBacklight, commandFromPc});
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
    backlightEnabled = preferences.getBool(backlightKey, true);
    display.setBacklight(backlightEnabled);
    if (!loadNetworkSettings()) networkNotice = "Network read failed";
    Serial.setTxBufferSize(2048);
    Serial.begin(networkSettings.baud, bench::serialFrameCodes[networkSettings.framing]);
    bench::beginPc();
    bench::beginNetwork(networkSettings);
    startupPending = settings.enabled == 1;
    Serial.printf("PID bench ready Heating enable=%s Tmax=%.1f %s\n",
                  settings.enabled ? "ON" : "OFF", settings.maxTemperature,
                  storageFault ? "Control save failed" : "");
}

void loop() {
    const uint32_t now = millis();
    const bool sampleDue = bench::serviceHeat(now);
    bench::servicePcTarget(now);
    bench::serviceSerial(handlePcLine);
    const bool wasEnabled = settings.enabled == 1;
    auto command = display.update(now, bench::heatStatus(), settings, networkSettings, backlightEnabled);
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
        saveControl(settings, wasEnabled);
    }
    bool newBacklight;
    if (display.takeBacklightChange(newBacklight) && !saveBacklight(newBacklight)) {
        display.showNotice("Backlight save error");
    }
    if (display.takeNetworkChange()) {
        saveNetwork(networkSettings);
    }
    if (sampleDue) {
        if (startupPending && now >= startupDelayMs) {
            startupPending = false;
            bench::commandHeat(bench::HeatCommand::Start);
        }
        auto effective = settings;
        effective.setpoint = bench::effectivePcTarget(settings.setpoint);
        bench::sampleHeat(now, effective);
        sampleAmbient(now);
        networkStatus = bench::readNetworkStatus();
        display.render(now, bench::heatStatus(), effective, networkStatus, ambientC, storageFault, networkNotice);
        bench::applyHeat();
    }
    bench::flushPcReply();
    delay(1);
}
