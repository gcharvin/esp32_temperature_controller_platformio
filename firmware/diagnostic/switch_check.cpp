// Supervised bench test for the B power switch.
#include <Arduino.h>
#include <math.h>
#include "BenchAdc.h"
#include "BenchLcd.h"
#include "../temperature/Ntc.h"

namespace {
bench::BenchLcd lcd;
constexpr uint32_t debounceMs = 30;
constexpr uint32_t maxOnMs = 2000;
constexpr uint32_t ntcSamplePeriodMs = 250;
constexpr uint32_t lcdUpdatePeriodMs = 1000;

bool wasPressed = true;
bool ready = false;
bool outputOn = false;
uint32_t inputChangedAt = 0;
uint32_t outputStartedAt = 0;
bool ntcPending = false;
uint32_t lastNtcSampleAt = 0;
uint32_t ntcStartedAt = 0;
uint32_t lastLcdUpdateAt = 0;

void stopOutput() {
    digitalWrite(bench::enablePin, LOW);
    digitalWrite(bench::pwmPin, LOW);
    outputOn = false;
}

void reportOutput(const char *event) {
    Serial.printf("%lu ms PWM0=%u ENABLE=%u %s\n",
                  static_cast<unsigned long>(millis()),
                  unsigned(outputOn), unsigned(outputOn), event);
}

void showNtc(uint32_t now, float millivolts = NAN, float celsius = NAN) {
    if (uint32_t(now - lastLcdUpdateAt) < lcdUpdatePeriodMs) return;
    lastLcdUpdateAt = now;
    if (!lcd.address()) {
        if (!lcd.begin()) return;
        Serial.printf("LCD=0x%02X\n", unsigned(lcd.address()));
        lcd.line(0, "TEST IMPULSION");
        lcd.line(3, "Bouton : impulsion");
    }
    lcd.line(1, isfinite(celsius) ? "NTC " + String(celsius, 2) + " C" : "NTC indisponible");
    lcd.line(2, isfinite(millivolts) ? "ADC0 " + String(millivolts, 1) + " mV" : "ADC0 indisponible");
}

void sampleNtc(uint32_t now) {
    if (!ntcPending) {
        if (uint32_t(now - lastNtcSampleAt) < ntcSamplePeriodMs) return;
        lastNtcSampleAt = now;
        ntcPending = bench::startAdc();
        ntcStartedAt = millis();
        if (!ntcPending) {
            Serial.printf("%lu ms NTC=ADC unavailable\n", (unsigned long)now);
            showNtc(now);
        }
        return;
    }

    if (uint32_t(now - ntcStartedAt) < bench::adcConversionMs) return;
    ntcPending = false;
    uint16_t raw = 0;
    if (!bench::readAdc(raw)) {
        Serial.printf("%lu ms NTC=ADC unavailable\n", (unsigned long)now);
        showNtc(now);
        return;
    }

    const float millivolts = bench::adcMillivolts(raw);
    const float celsius = temperature::ntcCelsius(millivolts);
    if (!isfinite(celsius)) {
        Serial.printf("%lu ms ADC0=%.1f mV NTC=out of range\n", (unsigned long)now, millivolts);
        showNtc(now, millivolts);
        return;
    }

    Serial.printf("%lu ms ADC0=%.1f mV NTC=%.2f C\n", (unsigned long)now, millivolts, celsius);
    showNtc(now, millivolts, celsius);
}
}

void setup() {
    digitalWrite(bench::enablePin, LOW);
    digitalWrite(bench::pwmPin, LOW);
    pinMode(bench::enablePin, OUTPUT);
    pinMode(bench::pwmPin, OUTPUT);
    stopOutput();
    pinMode(bench::encoderButton, INPUT_PULLUP);
    inputChangedAt = millis();
    Serial.begin(115200);
    Wire.begin(21, 22, 100000);
    Wire.setTimeOut(10);
    reportOutput("switch-check NTC LCD ready");
}

void loop() {
    const uint32_t now = millis();
    const bool pressed = digitalRead(bench::encoderButton) == LOW;
    if (pressed != wasPressed) {
        inputChangedAt = now;
        wasPressed = pressed;
    }

    if (outputOn && (!pressed || uint32_t(now - outputStartedAt) >= maxOnMs)) {
        stopOutput();
        lastNtcSampleAt = now - ntcSamplePeriodMs;
        reportOutput(pressed ? "timeout" : "button released");
    }

    if (uint32_t(now - inputChangedAt) >= debounceMs) {
        if (!pressed) {
            ready = true;
        } else if (ready) {
            ready = false;
            ntcPending = false;
            outputStartedAt = now;
            digitalWrite(bench::pwmPin, HIGH);
            digitalWrite(bench::enablePin, HIGH);
            outputOn = true;
            reportOutput("button pressed");
        }
    }
    // Keep I2C transactions out of the active pulse.
    if (!outputOn) sampleNtc(now);
    delay(1);
}
