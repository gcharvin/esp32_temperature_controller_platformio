#include "BenchDisplay.h"
#include "BenchHeat.h"
#include "BenchAdc.h"
#include <Preferences.h>
#include <Wire.h>

namespace {
bench::BenchDisplay display;
temperature::Settings settings;
Preferences preferences;
constexpr char settingsKey[] = "settings-v1";
constexpr uint32_t startupDelayMs = 1000;
bool storageFault = false, startupPending = false;
float ambientC = NAN;
uint32_t lastAmbientAt = 0;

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
}

constexpr bench::BenchDisplay::Field bench::BenchDisplay::fields_[];

void setup() {
    bench::beginHeat();
    Wire.begin(21, 22, 100000);
    Wire.setTimeOut(10);
    display.begin();
    Serial.begin(115200);
    storageFault = !loadSettings();
    if (storageFault) settings.enabled = 0;
    startupPending = settings.enabled == 1;
    Serial.printf("PID bench ready Enable chauffe=%s Tmax=%.1f %s\n",
                  settings.enabled ? "ON" : "OFF", settings.maxTemperature,
                  storageFault ? "Erreur memoire" : "");
}

void loop() {
    const uint32_t now = millis();
    const bool sampleDue = bench::serviceHeat(now);
    const bool wasEnabled = settings.enabled == 1;
    const auto command = display.update(now, bench::heatStatus().running, settings);
    if (command != bench::HeatCommand::None) startupPending = false;
    bench::commandHeat(command);

    if (display.takeSettingsChanged()) {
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
            Serial.println("Erreur memoire: reglages non enregistres");
        } else if (enableChanged && settings.enabled) {
            bench::commandHeat(bench::HeatCommand::Start);
        }
    }
    if (sampleDue) {
        if (startupPending && now >= startupDelayMs) {
            startupPending = false;
            bench::commandHeat(bench::HeatCommand::Start);
        }
        bench::sampleHeat(now, settings);
        sampleAmbient(now);
        display.render(now, bench::heatStatus(), settings, ambientC, storageFault);
        bench::applyHeat();
    }
    delay(1);
}
