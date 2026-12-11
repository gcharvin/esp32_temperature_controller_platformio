#include "BenchHeat.h"
#include "BenchAdc.h"
#include "../temperature/Ntc.h"
#include <PID_v2.h>

namespace bench {
namespace {
constexpr uint32_t sampleMs = 250, staleMs = 500;
constexpr uint8_t pwmChannel = 0, pwmBits = 8, maxDuty = 25;
constexpr uint16_t pwmHz = 500;
constexpr float maxPercent = 100.0f * maxDuty / 255.0f;

PID_v2 pid(3.0, 0.15, 0.0, PID::Direct);
HeatStatus status;
bool pwmReady = false;
bool startPending = false;
uint8_t duty = 0;
uint32_t measuredAt = 0, lastSampleAt = 0;

void inhibit() {
    digitalWrite(enablePin, LOW);
    if (pwmReady) ledcWrite(pwmChannel, 0);
}

void stopRun(const char *reason) {
    inhibit();
    duty = 0;
    status.requestedPercent = 0;
    status.running = false;
    pid.SetMode(PID::Manual);
    status.message = reason;
    Serial.printf("STOP %s\n", reason);
}

bool checkRun(uint32_t now) {
    if (!status.running) return false;
    if (uint32_t(now - measuredAt) >= staleMs) stopRun("Mesure perimee");
    else if (digitalRead(faultPin) == LOW) stopRun("Defaut FAULT_N");
    return status.running;
}

void measureTemperature(const temperature::Settings &settings) {
    status.probe = ProbeState::Unavailable;
    status.millivolts = NAN;
    status.celsius = NAN;
    if (!startAdc()) return;
    delay(adcConversionMs);
    uint16_t raw = 0;
    if (!readAdc(raw)) return;
    status.millivolts = adcMillivolts(raw);
    if (status.millivolts <= temperature::openProbeMv) {
        status.probe = ProbeState::Open;
    } else if (status.millivolts >= temperature::shortedProbeMv) {
        status.probe = ProbeState::Shorted;
    } else {
        status.celsius = temperature::ntcCelsius(status.millivolts, settings.r25, settings.beta);
        status.probe = isfinite(status.celsius) && status.celsius >= temperature::minimumSetpoint
                           ? ProbeState::Valid : ProbeState::Invalid;
    }
}

const char *heatingFault(const temperature::Settings &settings) {
    switch (status.probe) {
        case ProbeState::Unavailable: return "ADC B indisponible";
        case ProbeState::Open: return "NTC debranchee";
        case ProbeState::Shorted: return "NTC court-circuit";
        case ProbeState::Invalid: return "NTC hors plage";
        case ProbeState::Valid: break;
    }
    if (settings.enabled != 1) return "Enable chauffe: OFF";
    if (!isfinite(settings.maxTemperature) ||
        settings.maxTemperature < temperature::minimumTemperatureLimit ||
        settings.maxTemperature > temperature::maximumTemperatureLimit) return "Limite T invalide";
    if (status.celsius >= settings.maxTemperature) return "ARRET: limite T";
    if (!isfinite(settings.setpoint) || settings.setpoint < temperature::minimumSetpoint ||
        settings.setpoint > settings.maxTemperature - temperature::setpointMargin) return "Consigne invalide";
    if (!pwmReady) return "Defaut PWM";
    if (digitalRead(faultPin) == LOW) return "Defaut FAULT_N";
    return nullptr;
}
}

void beginHeat() {
    digitalWrite(enablePin, LOW);
    digitalWrite(pwmPin, LOW);
    pinMode(enablePin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    pinMode(faultPin, INPUT);
    pwmReady = ledcSetup(pwmChannel, pwmHz, pwmBits) > 0;
    if (pwmReady) {
        ledcWrite(pwmChannel, 0);
        ledcAttachPin(pwmPin, pwmChannel);
    }
    inhibit();
    pid.SetSampleTime(sampleMs);
    pid.SetOutputLimits(0, maxPercent);
}

void commandHeat(HeatCommand command) {
    if (command == HeatCommand::Stop) {
        startPending = false;
        if (status.running) stopRun("ARRET");
    } else if (command == HeatCommand::Start && !status.running) {
        startPending = true;
    }
}

bool serviceHeat(uint32_t now) {
    checkRun(now);
    return uint32_t(now - lastSampleAt) >= sampleMs;
}

void sampleHeat(uint32_t now, const temperature::Settings &settings) {
    inhibit();
    lastSampleAt = now;
    measureTemperature(settings);
    measuredAt = now;
    const bool startRequested = startPending;
    startPending = false;

    const char *fault = heatingFault(settings);

    if (fault) {
        if (status.running) stopRun(fault);
        status.message = fault;
    } else if (startRequested && !status.running) {
        pid.SetTunings(settings.kp, settings.ki, settings.kd);
        pid.Start(status.celsius, 0.0, settings.setpoint);
        status.running = true;
        status.message = "PID actif";
        Serial.printf("START PID Kp=%.2f Ki=%.2f Kd=%.2f R25=%.0f Beta=%.0f Tmax=%.1f\n",
                      settings.kp, settings.ki, settings.kd, settings.r25,
                      settings.beta, settings.maxTemperature);
    } else if (!status.running) {
        status.message = "ARRET";
    }

    duty = 0;
    if (checkRun(millis())) {
        const double percent = pid.Run(status.celsius);
        if (isfinite(percent)) {
            duty = uint8_t(constrain(lround(percent * 255.0 / 100.0), 0L, long(maxDuty)));
        } else {
            stopRun("Calcul invalide");
        }
    }
    status.requestedPercent = 100.0f * duty / 255.0f;
    Serial.printf("%lu ms NTC=%.2f C cible=%.1f C demande=%.1f %% %s\n",
                  static_cast<unsigned long>(measuredAt), status.celsius, settings.setpoint,
                  status.requestedPercent, status.message);
}

void applyHeat() {
    if (checkRun(millis()) && duty) {
        ledcWrite(pwmChannel, duty);
        digitalWrite(enablePin, HIGH);
    }
}

const HeatStatus &heatStatus() { return status; }
}
