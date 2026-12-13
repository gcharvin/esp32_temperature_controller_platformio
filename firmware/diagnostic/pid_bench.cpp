#include "BenchDisplay.h"
#include "BenchHeat.h"
#include "BenchAdc.h"
#include "BenchNetwork.h"
#include "BenchPc.h"
#ifdef BENCH_ESPHOME
#include "BenchApp.h"
#else
#include "BenchOta.h"
#endif
#include <Preferences.h>
#include <Wire.h>

namespace {
bench::BenchDisplay display;
temperature::Settings settings;
bench::NetworkSettings networkSettings;
#ifndef BENCH_ESPHOME
bench::NetworkSettings savedNetworkSettings;
#endif
bench::NetworkStatus networkStatus;
Preferences preferences;
constexpr char settingsKey[] = "settings-v1";
constexpr char backlightKey[] = "lcd-light";
constexpr char gainsKey[] = "pid-before-v1";
constexpr char otaStoppedKey[] = "ota-stopped";
#ifndef BENCH_ESPHOME
constexpr char networkKey[] = "network-v1";
constexpr char otaKeyName[] = "ota-key-v1";
#endif
constexpr uint32_t bootPageMs = 500;
constexpr uint8_t lightSensorAddress = 0x23;
enum class BootStage { Ntc, Optional, Output, Summary, Finish, Done };
BootStage bootStage = BootStage::Ntc;
uint32_t bootPageAt = 0;
bool pwmInitialized = false, lightProbeStarted = false;
constexpr uint32_t usbFlashWaitMs = 15000;
enum class UpdateMode { None, Usb, Ota };
enum class UpdatePreparation { Ready, NoDisplay, Busy };
UpdateMode updateMode = UpdateMode::None;
uint32_t usbFlashPreparedAt = 0;
bool storageFault = false, startupPending = false;
bool backlightEnabled = true;
bool gainBackupAvailable = false;
const char *networkNotice = nullptr;
float ambientC = NAN;
uint32_t lastAmbientAt = 0;

struct Gains { float kp, ki, kd; };

bool savePreviousGains() {
    const Gains gains{settings.kp, settings.ki, settings.kd};
    if (preferences.putBytes(gainsKey, &gains, sizeof(gains)) != sizeof(gains)) return false;
    gainBackupAvailable = true;
    return true;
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
    return nullptr;
}

void sampleAmbient(uint32_t now) {
    if (uint32_t(now - lastAmbientAt) < 1000) return;
    lastAmbientAt = now;
    uint16_t raw = 0;
    ambientC = bench::readRegister(0x48, 0, raw) ? bench::signedAdc(raw) / 128.0f : NAN;
}

void startLightProbe() {
    // Same power-on and high-resolution commands as the bench diagnostic.
    Wire.beginTransmission(lightSensorAddress);
    Wire.write(0x01);
    if (Wire.endTransmission() != 0) return;
    Wire.beginTransmission(lightSensorAddress);
    Wire.write(0x10);
    lightProbeStarted = Wire.endTransmission() == 0;
}

bool lightSensorResponded() {
    if (!lightProbeStarted || Wire.requestFrom(lightSensorAddress, uint8_t(2)) != 2) return false;
    Wire.read();
    Wire.read();
    return true;
}

bool serviceBootCheck(uint32_t now) {
    if (bootStage == BootStage::Done) return false;
    if (uint32_t(now - bootPageAt) < bootPageMs) return true;
    bootPageAt = now;

    switch (bootStage) {
        case BootStage::Ntc: {
            bench::sampleHeat(now, settings, false);
            const auto &heat = bench::heatStatus();
            const bool boardOnline = heat.probe != bench::ProbeState::Unavailable;
            display.showSystemPage("1/3 Temperature",
                                   boardOnline ? "PCB B ADC: OK" : "PCB B ADC offline",
                                   !boardOnline ? "NTC: unavailable" :
                                   heat.probe == bench::ProbeState::Valid ? "NTC: OK" : heat.message, "");
            bootStage = BootStage::Optional;
            break;
        }
        case BootStage::Optional:
            sampleAmbient(now);
            display.showSystemPage("2/3 Optional sensors", isfinite(ambientC) ? "TMP117: OK" : "TMP117: not found",
                                   lightSensorResponded() ? "BH1750: OK" : "BH1750: not found", "");
            bootStage = BootStage::Output;
            break;
        case BootStage::Output: {
            const bool boardOnline = bench::heatStatus().probe != bench::ProbeState::Unavailable;
            const char *fault = !boardOnline ? "FAULT_N: unknown" :
                                digitalRead(bench::faultPin) == LOW ? "FAULT_N: active" : "FAULT_N: OK";
            display.showSystemPage("3/3 Heater control", pwmInitialized ? "PWM setup: OK" : "PWM setup: failed",
                                   fault, "Load: not verified");
            bootStage = BootStage::Summary;
            break;
        }
        case BootStage::Summary: {
            bench::sampleHeat(now, settings, false);
            const char *fault = storageFault ? "Settings read failed" : bench::heatStatus().blockingFault;
            if (fault) startupPending = false;
            display.showSystemPage(fault ? "Startup check failed" : "Required checks OK",
                                   fault ? fault : startupPending ? "PID starting" : "PID remains off",
                                   fault ? "PID remains off" : "", "");
            Serial.printf("STARTUP %s\n", fault ? fault : "OK");
            bootStage = BootStage::Finish;
            break;
        }
        case BootStage::Finish:
            bootStage = BootStage::Done;
            return false;
        case BootStage::Done: break;
    }
    return true;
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

#ifndef BENCH_ESPHOME
bool loadNetworkSettings() {
    if (!preferences.isKey(networkKey)) return true;
    bench::NetworkSettings saved;
    if (preferences.getBytes(networkKey, &saved, sizeof(saved)) != sizeof(saved) ||
        !bench::validNetworkSettings(saved)) return false;
    networkSettings = saved;
    savedNetworkSettings = saved;
    return true;
}
#endif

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
#ifdef BENCH_ESPHOME
    bench::pauseHeatOutput();
    if (!bench::saveStationWifi(next)) return false;
    bench::readStationWifi(networkSettings);
    return true;
#else
    bench::pauseHeatOutput();
    if (preferences.putBytes(networkKey, &next, sizeof(next)) != sizeof(next)) {
        networkSettings = savedNetworkSettings;
        networkNotice = "Network save failed";
        return false;
    }
    networkSettings = savedNetworkSettings = next;
    networkNotice = "Restart to apply";
    return true;
#endif
}

bool saveOtaKey(const char *key) {
#ifdef BENCH_ESPHOME
    (void) key;
    return false;
#else
    bool saved;
    if (key[0]) saved = preferences.putString(otaKeyName, key) == strlen(key);
    else saved = !preferences.isKey(otaKeyName) || preferences.remove(otaKeyName);
    return saved && bench::configureOtaKey(key);
#endif
}

UpdatePreparation beginFirmwareUpdate(UpdateMode mode) {
    if ((updateMode != UpdateMode::None && updateMode != mode) || bench::pcAcquisitionActive() ||
        bench::acquisitionProgramRunning() || bench::trialInProgress()) {
        return UpdatePreparation::Busy;
    }
    commandFromPc(bench::HeatCommand::Stop);
    bench::pauseHeatOutput();
    updateMode = mode;
    if (mode == UpdateMode::Usb) usbFlashPreparedAt = millis();
    return display.showFlashing() ? UpdatePreparation::Ready : UpdatePreparation::NoDisplay;
}

void endFirmwareUpdate() {
    updateMode = UpdateMode::None;
    display.resumeAfterFlash(backlightEnabled);
}

#ifndef BENCH_ESPHOME
bool prepareOtaUpdate() {
    if (bootStage != BootStage::Done || beginFirmwareUpdate(UpdateMode::Ota) == UpdatePreparation::Busy)
        return false;
    if (preferences.putBool(otaStoppedKey, true) == 1) return true;
    endFirmwareUpdate();
    return false;
}

void finishFailedOta() {
    preferences.remove(otaStoppedKey);
    endFirmwareUpdate();
    display.showNotice("OTA update failed");
}
#endif

void handleControllerLine(const char *line) {
    if (strcmp(line, "FLASH PREPARE") == 0) {
        switch (beginFirmwareUpdate(UpdateMode::Usb)) {
            case UpdatePreparation::Ready: Serial.println("FLASH READY"); break;
            case UpdatePreparation::NoDisplay: Serial.println("FLASH NO LCD"); break;
            case UpdatePreparation::Busy: Serial.println("FLASH BUSY"); break;
        }
        return;
    }
    if (updateMode != UpdateMode::None || bootStage != BootStage::Done) return;
#ifdef BENCH_ESPHOME
    bench::readStationWifi(networkSettings);
#endif
    bench::handlePcLine(line, {settings, networkSettings, networkStatus, ambientC,
                              storageFault, networkNotice, backlightEnabled,
                              saveControlFromPc, saveNetwork, saveOtaKey, saveBacklight, commandFromPc,
                              gainBackupAvailable, savePreviousGains, restorePreviousGains});
}
}

constexpr bench::BenchDisplay::Field bench::BenchDisplay::fields_[];

namespace bench {
void setupController() {
    pwmInitialized = bench::beginHeat();
    Wire.begin(21, 22, 100000);
    Wire.setTimeOut(10);
    display.begin();
    storageFault = !loadSettings();
    if (storageFault) settings.enabled = 0;
    gainBackupAvailable = preferences.getBytesLength(gainsKey) == sizeof(Gains);
    backlightEnabled = preferences.getBool(backlightKey, true);
    display.setBacklight(backlightEnabled);
    display.showSystemPage("Startup check", "Checking sensors...", "", "");
    startLightProbe();
#ifndef BENCH_ESPHOME
    if (!loadNetworkSettings()) networkNotice = "Network read failed";
#endif
    Serial.setTxBufferSize(2048);
    Serial.begin(networkSettings.baud, bench::serialFrameCodes[networkSettings.framing]);
    bench::beginPc();
    bench::beginNetwork(networkSettings);
#ifndef BENCH_ESPHOME
    bench::configureOtaKey(preferences.getString(otaKeyName, "").c_str());
#endif
    const bool otaStopped = preferences.getBool(otaStoppedKey, false);
    if (otaStopped) preferences.remove(otaStoppedKey);
    const bool keepStopped = bench::consumePcRestart() || otaStopped;
    startupPending = settings.enabled == 1 && !keepStopped;
    bootPageAt = millis();
    Serial.printf("PID bench ready Heating enable=%s Tmax=%.1f %s\n",
                  settings.enabled ? "ON" : "OFF", settings.maxTemperature,
                  storageFault ? "Control save failed" : "");
}

void serviceController() {
    const uint32_t now = millis();
    const bool sampleDue = bench::serviceHeat(now);
    bench::servicePcControl(now);
#ifndef BENCH_ESPHOME
    bench::serviceOta(prepareOtaUpdate, finishFailedOta);
#endif
    bench::serviceSerial(handleControllerLine);
    if (updateMode != UpdateMode::None) {
        if (updateMode == UpdateMode::Ota || uint32_t(millis() - usbFlashPreparedAt) < usbFlashWaitMs) {
            return;
        }
        endFirmwareUpdate();
    }
    if (serviceBootCheck(now)) {
        return;
    }
#ifdef BENCH_ESPHOME
    const auto previous = settings;
#endif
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
#ifdef BENCH_ESPHOME
        if (bench::pcAcquisitionActive() || bench::heatStatus().running || bench::trialInProgress()) {
            display.showNotice("Stop before restore");
        } else
#endif
        {
            startupPending = false;
            bench::commandHeat(bench::HeatCommand::Stop);
            const char *error = restorePreviousGains();
            const char *result = error ? error : "PID gains restored";
            display.showNotice(result);
            Serial.println(result);
        }
    }

    if (display.takeControlChange()) {
#ifdef BENCH_ESPHOME
        if (bench::pcAcquisitionActive() && settings.enabled) {
            settings = previous;
            display.showNotice("USB acquisition");
        } else
#endif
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
        if (startupPending) {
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
}

#ifdef BENCH_ESPHOME
void stopController() {
    commandFromPc(HeatCommand::Stop);
    clearPcTarget();
    pauseHeatOutput();
}

void beginNetworkUpdate() {
    stopController();
    updateMode = UpdateMode::Ota;
    if (preferences.putBool(otaStoppedKey, true) != 1) {
        Serial.println("Could not save post-OTA stop");
    }
    display.showFlashing();
}

void cancelNetworkUpdate() {
    if (updateMode != UpdateMode::Ota) return;
    preferences.remove(otaStoppedKey);
    endFirmwareUpdate();
    display.showNotice("OTA update failed");
}

float currentTemperature() {
    const auto &heat = heatStatus();
    return heat.probe == ProbeState::Valid && uint32_t(millis() - heat.sampleAt) < 500 ? heat.celsius : NAN;
}

float effectiveSetpoint() { return effectivePcTarget(settings.setpoint); }

bool setRemoteSetpoint(float celsius) {
    if (bootStage != BootStage::Done || updateMode != UpdateMode::None ||
        pcAcquisitionActive() || acquisitionProgramRunning() || trialInProgress() ||
        !isfinite(celsius) || celsius < temperature::minimumSetpoint ||
        celsius > settings.maxTemperature - temperature::setpointMargin) return false;
    if (celsius == settings.setpoint) return true;
    auto next = settings;
    next.setpoint = celsius;
    return saveControlFromPc(next);
}
#endif
}

#ifndef BENCH_ESPHOME
void setup() { bench::setupController(); }
void loop() {
    bench::serviceController();
    delay(1);
}
#endif
