// Supervised PID commissioning for A/B and the 10-ohm bench heater.
#include <Arduino.h>
#include <PID_v2.h>
#include "BenchAdc.h"
#include "BenchLcd.h"
#include "BenchNtc.h"

namespace {
constexpr uint32_t sampleMs = 250, staleMs = 500, debounceMs = 30, runLimitMs = 45000;
constexpr uint32_t displayMs = 1000;
constexpr uint8_t pwmChannel = 0, pwmBits = 8, maxDuty = 25;
constexpr uint16_t pwmHz = 500;
constexpr float setpointC = 30.0f, minProbeC = 5.0f, cutoffC = 35.0f;
constexpr float maxPercent = 100.0f * maxDuty / 255.0f;

// Output units: percentage points. Gently tuned initial PI trial (Kd = 0).
PID_v2 pid(3.0, 0.15, 0.0, PID::Direct);
bench::BenchLcd lcd;

bool pwmReady = false, running = false, armed = false;
bool pressed = true;
bool adcWasReachable = false;
uint32_t buttonChangedAt = 0, startedAt = 0, lastSampleAt = 0;
uint32_t measuredAt = 0, lastDisplayAt = 0;
const char *state = "ARRET";

void inhibit() {
    digitalWrite(bench::enablePin, LOW);
    if (pwmReady) ledcWrite(pwmChannel, 0);
}

void stopRun(const char *reason) {
    inhibit();
    running = false;
    pid.SetMode(PID::Manual);
    state = reason;
    Serial.printf("STOP %s\n", reason);
}

bool checkRun(uint32_t now) {
    if (!running) return false;
    if (digitalRead(bench::encoderButton) != LOW) stopRun("Bouton relache");
    else if (uint32_t(now - startedAt) >= runLimitMs) stopRun("Temps ecoule");
    else if (uint32_t(now - measuredAt) >= staleMs) stopRun("Mesure perimee");
    else if (digitalRead(bench::faultPin) == LOW) stopRun("Defaut FAULT_N");
    return running;
}

float measureTemperature() {
    if (bench::startAdc()) {
        delay(bench::adcConversionMs);
        uint16_t raw = 0;
        if (bench::readAdc(raw)) {
            adcWasReachable = true;
            return bench::ntcCelsius(bench::adcMillivolts(raw));
        }
    }

    // Both peripherals share the external supply, while USB can keep the ESP32 running.
    if (adcWasReachable) lcd.invalidate();
    adcWasReachable = false;
    return NAN;
}

void showStatus(uint32_t now, float temperature, uint8_t duty) {
    if (uint32_t(now - lastDisplayAt) < displayMs) return;
    lastDisplayAt = now;
    if (!lcd.address() && !lcd.begin()) return;
    lcd.line(0, "PID BANC");
    lcd.line(1, isfinite(temperature) ? "NTC " + String(temperature, 2) + " C" : "NTC indisponible");
    lcd.line(2, "C " + String(setpointC, 1) + " PWM " + String(100.0f * duty / 255.0f, 1) + "%");
    lcd.line(3, state);
}

void sampleAndControl(uint32_t now) {
    // Lower ENABLE before conversions, display writes and serial I/O.
    inhibit();
    lastSampleAt = now;
    const float temperature = measureTemperature();
    measuredAt = now;
    const uint32_t afterRead = millis();

    const char *fault = nullptr;
    if (!pwmReady) fault = "Defaut PWM";
    else if (!isfinite(temperature) || temperature < minProbeC) fault = "Defaut sonde";
    else if (temperature >= cutoffC) fault = "Limite 35 C";
    else if (digitalRead(bench::faultPin) == LOW) fault = "Defaut FAULT_N";
    if (fault) {
        if (running) stopRun(fault);
        state = fault;
    } else if (!running && armed && !pressed) {
        state = "Maintenir bouton";
    }

    if (armed && pressed && uint32_t(afterRead - buttonChangedAt) >= debounceMs) {
        armed = false;
        if (!fault && digitalRead(bench::encoderButton) == LOW) {
            pid.Start(temperature, 0.0, setpointC);
            startedAt = afterRead;
            running = true;
            state = "PID actif";
            Serial.println("START PID");
        }
    }

    uint8_t duty = 0;
    if (checkRun(millis())) {
        const double percent = pid.Run(temperature);
        if (isfinite(percent)) {
            duty = uint8_t(constrain(lround(percent * 255.0 / 100.0), 0L, long(maxDuty)));
        } else {
            stopRun("Calcul invalide");
        }
    }

    const float requestedPercent = 100.0f * duty / 255.0f;
    Serial.printf("%lu ms NTC=%.2f C cible=%.1f C demande=%.1f %% %s\n",
                  static_cast<unsigned long>(measuredAt), temperature, setpointC, requestedPercent, state);
    showStatus(measuredAt, temperature, duty);

    if (duty && checkRun(millis())) {
        ledcWrite(pwmChannel, duty);
        digitalWrite(bench::enablePin, HIGH);
    }
}
}

void setup() {
    digitalWrite(bench::enablePin, LOW);
    digitalWrite(bench::pwmPin, LOW);
    pinMode(bench::enablePin, OUTPUT);
    pinMode(bench::pwmPin, OUTPUT);
    pinMode(bench::encoderButton, INPUT_PULLUP);
    pinMode(bench::faultPin, INPUT);
    pwmReady = ledcSetup(pwmChannel, pwmHz, pwmBits) > 0;
    if (pwmReady) {
        ledcWrite(pwmChannel, 0);
        ledcAttachPin(bench::pwmPin, pwmChannel);
    }
    inhibit();
    pid.SetSampleTime(sampleMs);
    pid.SetOutputLimits(0, maxPercent);
    Wire.begin(21, 22, 100000);
    Wire.setTimeOut(10);
    Serial.begin(115200);
    Serial.println("PID bench ready ENABLE=0");
    buttonChangedAt = millis();
}

void loop() {
    const uint32_t now = millis();
    const bool held = digitalRead(bench::encoderButton) == LOW;
    if (held != pressed) {
        pressed = held;
        buttonChangedAt = now;
    }
    if (!pressed && uint32_t(now - buttonChangedAt) >= debounceMs) armed = true;
    checkRun(now);
    if (uint32_t(now - lastSampleAt) >= sampleMs) sampleAndControl(now);
    delay(1);
}
